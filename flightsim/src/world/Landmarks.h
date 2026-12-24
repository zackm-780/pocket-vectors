#pragma once
// W9b: draws the landmarks (world/LandmarkMesh.h) around the camera: after the ground and the
// airports, before the traffic.
//
// The obstacles are taken by 0.25 degree cell: a cell is built when it comes within rangeM and
// freed beyond 1.4 x rangeM, one build at most per frame, and built again when finer terrain has
// moved the ground under it. Each cell is a few static meshes (drawn nearest cell first, within a
// cell and triangle budget); the lights of all cells are one point draw, blinking in the shader.
// Nothing happens without obstacle data. No heap allocation per frame except while a cell is built.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "core/Geo.h"
#include "core/TerrainQuery.h"
#include "gfx/Camera.h"
#include "gfx/GlApi.h"
#include "gfx/Shader.h"
#include "world/Atmosphere.h"
#include "world/LandmarkMesh.h"
#include "world/ObstacleDb.h"

namespace fsim::world {

struct LandmarkRenderConfig {
    double rangeM = 25000;  // cells are loaded and drawn within this
    LandmarkKinds kinds = kAllLandmarks;
    double rebuildEveryS = 1.0;  // per cell, at most
};

struct LandmarkRenderStats {
    int cellsLoaded = 0;  // cells held that have landmarks
    int cellsDrawn = 0, meshesDrawn = 0;
    int triangles = 0;  // drawn, last render()
    int lights = 0;     // in the light draw, 0 when it was left out
    int drawCalls = 0;
    int builds = 0, rebuilds = 0;            // since the last setObstacles / setConfig
    double lastBuildMs = 0, maxBuildMs = 0;  // build and upload

    std::string summary() const;
};

class Landmarks {
public:
    static constexpr int kMaxCells = 96;  // held at once, empty ones included
    static constexpr int kMaxCellsDrawn = 6;
    static constexpr int kMaxTrianglesDrawn = 12000;
    static constexpr int kMaxLights = 2048;
    static constexpr int kGroundChecksPerFrame = 16;

    Landmarks(const gfx::GlApi& gl, gfx::GlFlavor flavor) : gl_(gl), flavor_(flavor) {}
    ~Landmarks();
    Landmarks(const Landmarks&) = delete;
    Landmarks& operator=(const Landmarks&) = delete;

    bool init();
    // Either frees everything when it changes. db and terrain must outlive this or be replaced;
    // nullptr: nothing is drawn.
    void setObstacles(const ObstacleDb* db);
    void setTerrain(const TerrainQuery* terrain);
    void setConfig(const LandmarkRenderConfig& config);

    // Loads, frees and rebuilds cells as needed, then draws into the bound framebuffer. clockS
    // drives the blinking.
    void render(const gfx::Camera& camera, int viewportH, const Atmosphere& atmosphere,
                double clockS);
    void clearFrame();  // a frame without landmarks: the per-frame stats are zero

    const LandmarkRenderStats& stats() const { return stats_; }

private:
    struct GpuMesh {
        gfx::GLuint vbo = 0, ibo = 0;
        int indexCount = 0;
        std::array<float, 3> centerM{};
        float radiusM = 0, maxHeightM = 0;
    };
    struct Cell {
        bool used = false;
        bool stale = false;  // the ground under it has changed
        int row = 0, col = 0;
        Ecef anchor;
        float upEcef[3] = {0, 0, 1};
        double builtAtS = 0;  // wallS()
        double distM = 0;     // from the eye, this frame
        std::vector<GpuMesh> meshes;
        std::vector<LandmarkLight> lights;
        std::vector<LandmarkCell::Ground> grounds;
    };
    struct LightVertex {
        float posM[3];
        std::uint8_t info[4];  // mode, phase * 255, byDay, byNight
    };

    void freeCell(Cell& cell);
    void freeAll();
    void updateCells(const gfx::Camera& camera);
    // Frees far cells and builds the nearest missing one. False: none was built.
    bool loadCells(const GeoPos& eye);
    void build(Cell& cell, bool rebuild);
    void upload(Cell& cell);
    void checkGround(const gfx::Camera& camera);
    void uploadLights();
    void drawMeshes(const gfx::Camera& camera, int viewportH, const Atmosphere& atmosphere);
    void drawLights(const gfx::Camera& camera, int viewportH, const Atmosphere& atmosphere,
                    double clockS);
    double wallS() const;

    const gfx::GlApi& gl_;
    gfx::GlFlavor flavor_;
    gfx::ShaderProgram meshProgram_, lightProgram_;
    gfx::GLint uMvp_ = -1, uMv_ = -1, uUp_ = -1, uSun_ = -1, uAmbient_ = -1, uDiffuse_ = -1,
               uView_ = -1, uLMvp_ = -1, uLMv_ = -1, uLEye_ = -1, uLState_ = -1, uLSize_ = -1;
    FogUniforms meshFog_, lightFog_;
    gfx::GLuint lightVbo_ = 0;

    const ObstacleDb* db_ = nullptr;
    const TerrainQuery* terrain_ = nullptr;
    LandmarkRenderConfig config_;

    std::vector<Cell> cells_;  // kMaxCells slots
    std::vector<const Obstacle*> found_;
    LandmarkCell scratch_;
    std::vector<LightVertex> lightVerts_;
    Ecef lightAnchor_;
    bool lightsChanged_ = false;
    bool haveDayLight_ = false;

    bool haveScan_ = false;
    bool missing_ = false;  // cells within range are still to be built
    double scanLatDeg_ = 0, scanLonDeg_ = 0;
    int checkCell_ = 0;
    std::size_t checkGround_ = 0;

    LandmarkRenderStats stats_;
};

}  // namespace fsim::world

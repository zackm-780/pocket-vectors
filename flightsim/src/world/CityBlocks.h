#pragma once
// W9c: draws the city blocks (world/CityMesh.h) near the ground around the camera: after the
// terrain and before the airports, whose lights do not write depth: a box drawn after them would
// paint over a light in front of it.
//
// One static mesh and one draw per city tile. A tile is built when it comes within rangeM and its
// terrain is loaded in full detail, one at most per frame, nearest first; it is freed beyond
// 1.3 x rangeM, and built again when the ground under it has moved. Each frame draws, nearest tile
// first, the boxes that are shown that far away, within a budget of triangles and draws; in the
// shader a box sinks into the ground at the end of its distance, so nothing pops.
// No heap allocation per frame except while a tile is built.

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "core/Geo.h"
#include "core/NavDatabase.h"
#include "core/TerrainQuery.h"
#include "gfx/Camera.h"
#include "gfx/GlApi.h"
#include "gfx/Shader.h"
#include "world/Atmosphere.h"
#include "world/CityMesh.h"
#include "world/TerrainRendererLod.h"  // NodeBox
#include "world/terrain/TileScheme.h"

namespace fsim::world {

struct CityConfig {
    CityDetail detail;           // detail.rangeM 0: no city at all
    double maxAglM = 914.4;      // 3,000 ft: nothing above
    double fadeAglM = 762.0;     // 2,500 ft: from here up the boxes sink
    double buildAglM = 1066.8;   // 3,500 ft: no tile is built above
    double rebuildEveryS = 1.0;  // per tile, at most
};

struct CityStats {
    int tilesHeld = 0;                                            // that have boxes
    int tilesDrawn = 0, boxes = 0, triangles = 0, drawCalls = 0;  // last render()
    bool limited = false;                     // last render(): the budget left boxes out
    long limitedFrames = 0, drawnFrames = 0;  // since the last setConfig / setTerrain
    int builds = 0, rebuilds = 0;             // tiles with boxes, since then
    double lastBuildMs = 0, maxBuildMs = 0;   // place, build and upload

    std::string summary() const;  // one log line, "city: ..."
};

class CityBlocks {
public:
    static constexpr int kMaxTiles = 256;  // held at once, empty ones included
    static constexpr int kMaxTilesDrawn = 24;
    static constexpr int kMaxTrianglesDrawn = 8000;
    static constexpr int kGroundChecksPerFrame = 16;
    static constexpr int kGroundProbes = 8;  // boxes per tile whose ground is checked

    CityBlocks(const gfx::GlApi& gl, gfx::GlFlavor flavor) : gl_(gl), flavor_(flavor) {}
    ~CityBlocks();
    CityBlocks(const CityBlocks&) = delete;
    CityBlocks& operator=(const CityBlocks&) = delete;

    bool init();
    // Each frees everything when it changes. They must outlive this or be replaced. terrain
    // nullptr: nothing is drawn. nav nullptr: no airports to stay clear of.
    void setTerrain(const TerrainQuery* terrain);
    void setNavDatabase(const NavDatabase* nav);
    void setConfig(const CityConfig& config);

    // Builds, frees and rebuilds tiles as needed, then draws into the bound framebuffer.
    void render(const gfx::Camera& camera, const Atmosphere& atmosphere);
    void clearFrame();  // a frame without the city: the per-frame stats are zero

    const CityStats& stats() const { return stats_; }

private:
    struct Probe {
        double latDeg = 0, lonDeg = 0;
        float groundM = 0;
    };
    struct Tile {
        bool used = false;
        bool stale = false;  // the ground under it has moved
        terrain::TileId id;
        gfx::GLuint vbo = 0, ibo = 0;  // 0: nothing stands here
        int boxes = 0, lots = 0;
        Ecef anchor;
        float upEcef[3] = {0, 0, 1};
        NodeBox box;  // around the boxes, for culling and the distance
        double builtAtS = 0;
        std::array<Probe, kGroundProbes> probes{};
        int probeCount = 0;
    };

    void freeTile(Tile& tile);
    void freeAll();
    void updateTiles(const gfx::Camera& camera, double aglM);
    // Frees far tiles and builds the nearest missing one that is ready. False: none was built.
    bool loadTiles(const GeoPos& eye);
    void build(Tile& tile, bool rebuild);
    void checkGround();
    void draw(const gfx::Camera& camera, const Atmosphere& atmosphere, double aglM);

    const gfx::GlApi& gl_;
    gfx::GlFlavor flavor_;
    gfx::ShaderProgram program_;
    gfx::GLint uMvp_ = -1, uMv_ = -1, uUp_ = -1, uSun_ = -1, uAmbient_ = -1, uDiffuse_ = -1,
               uView_ = -1;
    FogUniforms fog_;

    const TerrainQuery* terrain_ = nullptr;
    const NavDatabase* nav_ = nullptr;
    CityConfig config_;

    std::vector<Tile> tiles_;  // kMaxTiles slots
    std::vector<terrain::TileId> wanted_;
    std::vector<CityBox> boxes_;
    CityMesh mesh_;

    bool haveScan_ = false;
    bool missing_ = false;  // tiles within range are still to be built
    double scanLatDeg_ = 0, scanLonDeg_ = 0;
    int checkTile_ = 0, checkProbe_ = 0;

    CityStats stats_;
};

}  // namespace fsim::world

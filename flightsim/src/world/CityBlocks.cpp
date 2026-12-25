#include "world/CityBlocks.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>

#include "core/Units.h"

namespace fsim::world {
using namespace fsim::gfx;  // GL constants

namespace {

constexpr GLenum kGlShort = 0x1402;  // missing from gfx/GlApi.h, as in Landmarks.cpp

constexpr double kFreeFactor = 1.3;  // of the range: tiles farther than this are freed
constexpr double kScanMoveM = 100.0;
constexpr double kGroundMoveM = 1.0;  // a tile is built again when the ground moved more
constexpr int kBoxIndices = 3 * kCityBoxTriangles;

// A box keeps its shape: the distance is that of its middle, and all of it sinks into the ground
// over the last fifth of its distance (and as the camera climbs, uView.x), so that its roof stays
// flat and ends below the ground. A box that is not up at all goes beyond the far plane (x and y
// stay, so that a triangle does not stretch across the screen). At night its windows glow, warm or
// cool; the roof less.
static_assert(kCityOffsetPerM == 64.0f, "the shader divides the offsets by 64");
static_assert(kCityHeightPerM == 8.0f, "the shader gets the height as aNormal.w * 127 / 8");
constexpr char kVertexBody[] =
    "attribute vec3 aMid;\n"     // the box's middle on the ground, from the anchor
    "attribute vec4 aOffset;\n"  // xyz: 1/64 m from there to the vertex; w: fade-out distance, m
    "attribute vec4 aNormal;\n"  // w: the box's height in 1/8 m, over 127
    "attribute vec4 aColor;\n"   // a: the light at night, below half warm, above cool
    "uniform mat4 uMvp;\n"
    "uniform mat4 uMv;\n"
    "uniform vec3 uUp;\n"
    "uniform vec3 uSun;\n"
    "uniform vec3 uAmbient;\n"
    "uniform vec3 uDiffuse;\n"
    "uniform vec3 uView;\n"  // how far up the boxes are (0..1), night factor, unused
    "varying vec3 vColor;\n"
    "void main() {\n"
    "  float dist = max(length((uMv * vec4(aMid, 1.0)).xyz), 1.0);\n"
    "  float fadeOut = max(aOffset.w, 1.0);\n"
    "  float grow = clamp((fadeOut - dist) / (0.2 * fadeOut), 0.0, 1.0) * uView.x;\n"
    "  float height = aNormal.w * (127.0 / 8.0);\n"
    "  vec3 pos = aMid + aOffset.xyz / 64.0 - uUp * ((height + 3.0) * (1.0 - grow));\n"
    "  vec3 lit = aColor.rgb * (uAmbient + uDiffuse * max(dot(aNormal.xyz, uSun), 0.0));\n"
    "  float cool = step(0.5, aColor.a);\n"
    "  float strength = (aColor.a * 255.0 - 128.0 * cool) / 127.0;\n"
    "  float wall = 1.0 - 0.7 * max(dot(aNormal.xyz, uUp), 0.0);\n"
    "  lit += strength * uView.y * wall\n"
    "         * mix(vec3(0.30, 0.22, 0.12), vec3(0.20, 0.24, 0.28), cool);\n"
    "  vColor = fsimApplyFog(lit, dist);\n"
    "  vec4 p = uMvp * vec4(pos, 1.0);\n"
    "  if (grow <= 0.0) p.z = 2.0 * p.w;\n"
    "  gl_Position = p;\n"
    "}\n";

constexpr char kFragmentBody[] = "varying vec3 vColor;\n"
                                 "void main() { gl_FragColor = vec4(vColor, 1.0); }\n";

double wallS() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

}  // namespace

std::string CityStats::summary() const {
    char buf[220];
    std::snprintf(buf, sizeof buf,
                  "city: %d tiles (%d held), %d boxes, %d draws, %d triangles, build max %.2f ms "
                  "(%d builds, %d rebuilds), limit in %ld of %ld frames",
                  tilesDrawn, tilesHeld, boxes, drawCalls, triangles, maxBuildMs, builds, rebuilds,
                  limitedFrames, drawnFrames);
    return buf;
}

CityBlocks::~CityBlocks() {
    freeAll();
}

bool CityBlocks::init() {
    const std::string vs = std::string(fogGlsl()) + kVertexBody;
    if (!program_.build(gl_, flavor_, vs.c_str(), kFragmentBody,
                        {"aMid", "aOffset", "aNormal", "aColor"}))
        return false;
    uMvp_ = program_.uniform("uMvp");
    uMv_ = program_.uniform("uMv");
    uUp_ = program_.uniform("uUp");
    uSun_ = program_.uniform("uSun");
    uAmbient_ = program_.uniform("uAmbient");
    uDiffuse_ = program_.uniform("uDiffuse");
    uView_ = program_.uniform("uView");
    fog_.locate(program_);
    tiles_.resize(kMaxTiles);
    wanted_.reserve(kMaxTiles);
    return true;
}

void CityBlocks::setTerrain(const TerrainQuery* terrain) {
    if (terrain == terrain_) return;
    freeAll();
    terrain_ = terrain;
}

void CityBlocks::setNavDatabase(const NavDatabase* nav) {
    if (nav == nav_) return;
    freeAll();
    nav_ = nav;
}

void CityBlocks::setConfig(const CityConfig& config) {
    if (config.detail.rangeM == config_.detail.rangeM &&
        config.detail.fullDetailM == config_.detail.fullDetailM &&
        config.maxAglM == config_.maxAglM && config.fadeAglM == config_.fadeAglM &&
        config.buildAglM == config_.buildAglM && config.rebuildEveryS == config_.rebuildEveryS)
        return;
    freeAll();
    config_ = config;
}

void CityBlocks::freeTile(Tile& tile) {
    if (tile.vbo) {
        gl_.DeleteBuffers(1, &tile.vbo);
        gl_.DeleteBuffers(1, &tile.ibo);
        --stats_.tilesHeld;
    }
    tile.vbo = tile.ibo = 0;
    tile.boxes = tile.lots = tile.probeCount = 0;
    tile.used = tile.stale = false;
}

void CityBlocks::freeAll() {
    for (Tile& t : tiles_)
        if (t.used) freeTile(t);
    haveScan_ = missing_ = false;
    checkTile_ = checkProbe_ = 0;
    stats_ = CityStats{};
}

void CityBlocks::clearFrame() {
    stats_.tilesDrawn = stats_.boxes = stats_.triangles = stats_.drawCalls = 0;
    stats_.limited = false;
}

void CityBlocks::build(Tile& tile, bool rebuild) {
    const auto start = std::chrono::steady_clock::now();
    placeCityBoxes(tile.id, *terrain_, nav_, config_.detail, boxes_);
    buildCityMesh(tile.id, boxes_, mesh_);
    const int count = static_cast<int>(mesh_.indices.size()) / kBoxIndices;

    const bool hadBoxes = tile.vbo != 0;
    if (count > 0) {
        if (!tile.vbo) gl_.GenBuffers(1, &tile.vbo);
        if (!tile.ibo) gl_.GenBuffers(1, &tile.ibo);
        gl_.BindBuffer(GL_ARRAY_BUFFER, tile.vbo);
        gl_.BufferData(GL_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(mesh_.verts.size() * sizeof(CityVertex)),
                       mesh_.verts.data(), GL_STATIC_DRAW);
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, tile.ibo);
        gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(mesh_.indices.size() * sizeof(std::uint16_t)),
                       mesh_.indices.data(), GL_STATIC_DRAW);
    } else if (hadBoxes) {
        gl_.DeleteBuffers(1, &tile.vbo);
        gl_.DeleteBuffers(1, &tile.ibo);
        tile.vbo = tile.ibo = 0;
    }
    stats_.tilesHeld += (count > 0 ? 1 : 0) - (hadBoxes ? 1 : 0);

    tile.boxes = count;
    tile.lots = cityLots(tile.id).count();
    tile.anchor = mesh_.anchor;
    std::copy(std::begin(mesh_.upEcef), std::end(mesh_.upEcef), std::begin(tile.upEcef));
    if (count > 0) tile.box = computeNodeBox(tile.id, mesh_.minM, mesh_.maxM);
    // Boxes spread over the order, to tell when the ground under the tile has moved.
    const int held = static_cast<int>(boxes_.size());
    tile.probeCount = std::min(held, kGroundProbes);
    for (int i = 0; i < tile.probeCount; ++i) {
        const CityBox& b = boxes_[static_cast<std::size_t>(i * held / tile.probeCount)];
        tile.probes[static_cast<std::size_t>(i)] = {b.latDeg, b.lonDeg, b.groundM};
    }
    tile.stale = false;
    tile.builtAtS = wallS();

    const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - start;
    stats_.lastBuildMs = took.count();
    stats_.maxBuildMs = std::max(stats_.maxBuildMs, took.count());
    if (rebuild)
        ++stats_.rebuilds;
    else if (count > 0)
        ++stats_.builds;
}

bool CityBlocks::loadTiles(const GeoPos& eye) {
    scanLatDeg_ = eye.latDeg;
    scanLonDeg_ = eye.lonDeg;
    haveScan_ = true;
    missing_ = false;
    const auto distM = [&](const terrain::TileId& id) {
        return terrain::distToTileM(id, eye.latDeg, eye.lonDeg);
    };
    for (Tile& t : tiles_)
        if (t.used && distM(t.id) > kFreeFactor * config_.detail.rangeM) freeTile(t);

    wanted_.clear();
    terrain::tilesIntersectingCircle(kCityTileLevel, eye.latDeg, eye.lonDeg, config_.detail.rangeM,
                                     wanted_);
    const auto held = [&](const terrain::TileId& id) {
        return std::any_of(tiles_.begin(), tiles_.end(),
                           [&](const Tile& t) { return t.used && t.id == id; });
    };
    wanted_.erase(std::remove_if(wanted_.begin(), wanted_.end(), held), wanted_.end());
    std::sort(
        wanted_.begin(), wanted_.end(),
        [&](const terrain::TileId& a, const terrain::TileId& b) { return distM(a) < distM(b); });

    bool built = false;
    for (const terrain::TileId& id : wanted_) {
        if (built) {
            missing_ = true;  // one build a frame: the next one takes it
            break;
        }
        const terrain::TileBounds b = terrain::bounds(id);
        if (!terrain_->isDetailReady(b.centerLatDeg(), b.centerLonDeg())) {
            missing_ = true;
            continue;
        }
        const auto slot =
            std::find_if(tiles_.begin(), tiles_.end(), [](const Tile& t) { return !t.used; });
        if (slot == tiles_.end()) break;
        slot->used = true;
        slot->id = id;
        build(*slot, false);
        built = true;
    }
    return built;
}

void CityBlocks::checkGround() {
    int left = kGroundChecksPerFrame;
    // Round robin over the probes of all tiles.
    for (int visited = 0; visited <= kMaxTiles && left > 0; ++visited) {
        Tile& t = tiles_[static_cast<std::size_t>(checkTile_)];
        if (t.used && !t.stale) {
            for (; checkProbe_ < t.probeCount && left > 0 && !t.stale; ++checkProbe_, --left) {
                const Probe& p = t.probes[static_cast<std::size_t>(checkProbe_)];
                if (std::fabs(terrain_->elevationM(p.latDeg, p.lonDeg) - p.groundM) > kGroundMoveM)
                    t.stale = true;
            }
            if (!t.stale && checkProbe_ < t.probeCount) return;  // go on next frame
        }
        checkProbe_ = 0;
        checkTile_ = (checkTile_ + 1) % kMaxTiles;
    }
}

void CityBlocks::updateTiles(const Camera& camera, double aglM) {
    const GeoPos& eye = camera.eyeGeo();
    const bool low = aglM < config_.buildAglM;
    bool built = false;
    if (!low)
        haveScan_ = false;  // look again on the way down
    else if (!haveScan_ || missing_ ||
             greatCircleDistM(scanLatDeg_, scanLonDeg_, eye.latDeg, eye.lonDeg) >= kScanMoveM)
        built = loadTiles(eye);
    checkGround();
    if (!low || built) return;

    // The nearest tile whose ground has moved, once its terrain is there in full again.
    const double nowS = wallS();
    Tile* due = nullptr;
    double dueM = 0;
    for (Tile& t : tiles_) {
        if (!t.used || !t.stale || nowS - t.builtAtS < config_.rebuildEveryS) continue;
        const double distM = terrain::distToTileM(t.id, eye.latDeg, eye.lonDeg);
        if (due && distM >= dueM) continue;
        const terrain::TileBounds b = terrain::bounds(t.id);
        if (!terrain_->isDetailReady(b.centerLatDeg(), b.centerLonDeg())) continue;
        due = &t;
        dueM = distM;
    }
    if (due) build(*due, true);
}

void CityBlocks::draw(const Camera& camera, const Atmosphere& atmosphere, double aglM) {
    static_assert(sizeof(CityVertex) == 28, "vertex layout");
    struct Visible {
        const Tile* tile;
        double distM;
        int boxes;
    };
    std::array<Visible, kMaxTiles> visible{};
    std::size_t count = 0;

    const double maxM =
        std::min(config_.detail.rangeM, static_cast<double>(atmosphere.fog().visibilityM));
    const Ecef& eye = camera.eyeEcef();
    const Frustum frustum = makeFrustum(camera.ecefToEye(), camera.vFovRad(), camera.aspect(),
                                        camera.nearM(), camera.farM());
    for (const Tile& t : tiles_) {
        if (!t.used || !t.vbo) continue;
        const double distM = distanceToBox(t.box, eye);
        if (distM >= maxM || !frustumIntersects(frustum, t.box, eye)) continue;
        const int boxes = cityBoxesShown(t.boxes, t.lots, config_.detail, distM);
        if (boxes > 0) visible[count++] = {&t, distM, boxes};
    }
    if (count == 0) return;
    std::sort(visible.begin(), visible.begin() + static_cast<std::ptrdiff_t>(count),
              [](const Visible& a, const Visible& b) { return a.distM < b.distM; });

    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);
    gl_.DepthMask(1);
    gl_.Disable(GL_BLEND);
    gl_.Enable(GL_CULL_FACE);  // closed boxes, CCW outside
    program_.use();
    fog_.set(gl_, atmosphere.fog());
    const LightParams& light = atmosphere.light();
    gl_.Uniform3f(uSun_, light.sunDirEcef[0], light.sunDirEcef[1], light.sunDirEcef[2]);
    gl_.Uniform3f(uAmbient_, light.ambientRgb[0] + light.moonRgb[0],
                  light.ambientRgb[1] + light.moonRgb[1], light.ambientRgb[2] + light.moonRgb[2]);
    gl_.Uniform3f(uDiffuse_, light.diffuseRgb[0], light.diffuseRgb[1], light.diffuseRgb[2]);
    const double show = std::clamp(
        (config_.maxAglM - aglM) / std::max(1.0, config_.maxAglM - config_.fadeAglM), 0.0, 1.0);
    gl_.Uniform3f(uView_, static_cast<float>(show), light.nightFactor, 0.0f);
    for (GLuint i = 0; i < 4; ++i) gl_.EnableVertexAttribArray(i);

    constexpr GLsizei kStride = sizeof(CityVertex);
    const auto at = [](std::size_t offset) { return reinterpret_cast<const void*>(offset); };
    int left = kMaxTrianglesDrawn / kCityBoxTriangles;  // boxes
    for (std::size_t i = 0; i < count; ++i) {
        if (left <= 0 || stats_.drawCalls == kMaxTilesDrawn) {
            stats_.limited = true;
            break;
        }
        const Tile& t = *visible[i].tile;
        const int boxes = std::min(visible[i].boxes, left);
        if (boxes < visible[i].boxes) stats_.limited = true;
        left -= boxes;

        const Mat4 mv = camera.modelView(t.anchor);
        const Mat4 mvp = camera.projection() * mv;
        gl_.UniformMatrix4fv(uMvp_, 1, 0, mvp.m);
        gl_.UniformMatrix4fv(uMv_, 1, 0, mv.m);
        gl_.Uniform3f(uUp_, t.upEcef[0], t.upEcef[1], t.upEcef[2]);
        gl_.BindBuffer(GL_ARRAY_BUFFER, t.vbo);
        gl_.VertexAttribPointer(0, 3, GL_FLOAT, 0, kStride, at(offsetof(CityVertex, midM)));
        gl_.VertexAttribPointer(1, 4, kGlShort, 0, kStride, at(offsetof(CityVertex, offset)));
        gl_.VertexAttribPointer(2, 4, GL_BYTE, 1, kStride, at(offsetof(CityVertex, normal)));
        gl_.VertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, 1, kStride, at(offsetof(CityVertex, rgba)));
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, t.ibo);
        gl_.DrawElements(GL_TRIANGLES, boxes * kBoxIndices, GL_UNSIGNED_SHORT, nullptr);
        ++stats_.drawCalls;
        ++stats_.tilesDrawn;
        stats_.boxes += boxes;
        stats_.triangles += boxes * kCityBoxTriangles;
    }
    for (GLuint i = 0; i < 4; ++i) gl_.DisableVertexAttribArray(i);
    gl_.Disable(GL_CULL_FACE);
    ++stats_.drawnFrames;
    if (stats_.limited) ++stats_.limitedFrames;
}

void CityBlocks::render(const Camera& camera, const Atmosphere& atmosphere) {
    clearFrame();
    if (!terrain_ || !program_.valid() || config_.detail.rangeM <= 0) return;
    const GeoPos& eye = camera.eyeGeo();
    const double aglM = eye.altMslM - terrain_->elevationM(eye.latDeg, eye.lonDeg);
    updateTiles(camera, aglM);
    if (aglM < config_.maxAglM) draw(camera, atmosphere, aglM);
}

}  // namespace fsim::world

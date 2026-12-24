#include "world/Landmarks.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>

#include "core/Log.h"
#include "core/Units.h"
#include "world/TrafficDrawList.h"  // trafficLightsOn

namespace fsim::world {
using namespace fsim::gfx;  // GL constants

namespace {

// Constants missing from gfx/GlApi.h, as in AirportRenderer.cpp.
constexpr GLenum kGlShort = 0x1402;
constexpr GLenum kGlOne = 1;
constexpr GLenum kGlProgramPointSize = 0x8642;  // desktop only; always on in ES2
constexpr GLenum kGlPointSprite = 0x8861;       // desktop only; always on in ES2

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr int kRows = static_cast<int>(180 / ObstacleDb::kCellDeg);
constexpr int kCols = static_cast<int>(360 / ObstacleDb::kCellDeg);
constexpr double kFreeFactor = 1.4;  // of the range: cells farther than this are freed
constexpr double kScanMoveM = 250.0;
constexpr float kMinPx = 1.5f;  // lower landmarks are not drawn
constexpr float kLightPeriodS = 1.5f;
constexpr float kPointDepthBias = 3e-6f;  // as the airports' lights
constexpr float kMaxPointPx = 10.0f;
constexpr std::size_t kMaxFound = 4096;

// Lit walls, haze, and a slow growth out of the ground: a landmark between 1.5 and 3 px high is
// only partly up, so nothing pops. Parts narrower than 1.2 px are widened (to 2.2 px at the thick
// end of one that ends in a point, so that the blades stay lines for most of their length). A
// vertex of a landmark that is not up at all goes beyond the far plane (x and y stay, so that a
// triangle with other vertices does not stretch across the screen).
static_assert(kLandmarkOffsetPerM == 32.0f, "the shader divides the offsets by 32");
constexpr char kMeshVertexBody[] =
    "attribute vec4 aPos;\n"     // from the anchor; w: the landmark's height
    "attribute vec4 aOffset;\n"  // 1/32 m: xyz from the part's axis, w above the ground
    "attribute vec4 aNormal;\n"  // w: the part ends in a point
    "attribute vec4 aColor;\n"   // a: how much it shows at night
    "uniform mat4 uMvp;\n"
    "uniform mat4 uMv;\n"
    "uniform vec3 uUp;\n"
    "uniform vec3 uSun;\n"
    "uniform vec3 uAmbient;\n"
    "uniform vec3 uDiffuse;\n"
    "uniform vec3 uView;\n"  // focal length in px, range in m, night factor
    "varying vec3 vColor;\n"
    "void main() {\n"
    "  float dist = max(length((uMv * vec4(aPos.xyz, 1.0)).xyz), 1.0);\n"
    "  float grow = clamp((aPos.w * uView.x / dist - 1.5) / 1.5, 0.0, 1.0)\n"
    "             * clamp((uView.y - dist) / (0.1 * uView.y), 0.0, 1.0);\n"
    "  vec3 off = aOffset.xyz / 32.0;\n"
    "  float r = length(off);\n"
    "  float leastPx = 0.6 + 0.5 * aNormal.w;\n"  // half the width
    "  float k = r > 0.0 ? max(1.0, leastPx * dist / (uView.x * r)) : 1.0;\n"
    "  float above = max(aOffset.w, 0.0) / 32.0;\n"
    "  vec3 pos = aPos.xyz + off * (k - 1.0) - uUp * (above * (1.0 - grow));\n"
    "  vec3 lit = aColor.rgb * (uAmbient + uDiffuse * max(dot(aNormal.xyz, uSun), 0.0));\n"
    // Windows are in the walls: roofs glow less.
    "  float wall = 1.0 - 0.7 * max(dot(aNormal.xyz, uUp), 0.0);\n"
    "  lit += aColor.a * uView.z * wall * vec3(0.28, 0.22, 0.13);\n"
    "  vColor = fsimApplyFog(lit, dist);\n"
    "  vec4 p = uMvp * vec4(pos, 1.0);\n"
    "  if (grow <= 0.0) p.z = 2.0 * p.w;\n"
    "  gl_Position = p;\n"
    "}\n";

constexpr char kMeshFragmentBody[] = "varying vec3 vColor;\n"
                                     "void main() { gl_FragColor = vec4(vColor, 1.0); }\n";

// aInfo: mode (LandmarkLightMode), phase * 255, byDay, byNight. A light is depth-tested a little
// toward the eye (its place on the screen stays), so that the mast or roof it sits on does not hide
// half of it.
static_assert(static_cast<int>(LandmarkLightMode::RedBlink) == 1 &&
                  static_cast<int>(LandmarkLightMode::WhiteFlash) == 2,
              "the shader knows the modes by number");
constexpr char kLightVertexBody[] =
    "attribute vec3 aPos;\n"
    "attribute vec4 aInfo;\n"
    "uniform mat4 uMvp;\n"
    "uniform mat4 uMv;\n"
    "uniform vec3 uEye;\n"    // from the anchor
    "uniform vec4 uState;\n"  // clock (0..1 of a period), night, range, focal length in px
    "uniform vec4 uSize;\n"   // point scale, max px, fog distance scale, depth bias
    "varying vec4 vColor;\n"
    "varying float vInner;\n"
    "void main() {\n"
    "  float dist = length((uMv * vec4(aPos, 1.0)).xyz);\n"
    "  float t = fract(uState.x + aInfo.y / 255.0);\n"
    "  vec3 col = vec3(1.0, 0.10, 0.04);\n"
    "  float sizeM = 2.0;\n"
    "  float leastPx = 3.0;\n"  // up to 2 km
    "  float on = 1.0;\n"
    "  if (aInfo.x > 1.5) {\n"  // white: a flash of 0.12 s
    "    col = vec3(1.0, 0.97, 0.92);\n"
    "    sizeM = 2.5;\n"
    "    leastPx = 5.0;\n"
    "    on = step(t, 0.08);\n"
    "  } else if (aInfo.x > 0.5) {\n"  // red, half of the time
    "    leastPx = 4.5;\n"
    "    on = smoothstep(0.0, 0.08, t) * (1.0 - smoothstep(0.5, 0.58, t));\n"
    "  }\n"
    "  float level = mix(0.7 * aInfo.z, aInfo.w, uState.y);\n"
    "  float edge = clamp((uState.z - dist) / (0.1 * uState.z), 0.0, 1.0);\n"
    "  float dim = mix(1.0, 0.6, smoothstep(3000.0, 18000.0, dist));\n"
    "  float a = on * level * edge * dim * fsimFogFactor(dist * uSize.z);\n"
    "  vColor = vec4(col, a);\n"
    // The least size goes down with the distance. By day a white flash needs less of it.
    "  float least = mix(leastPx, 2.5, smoothstep(2000.0, 20000.0, dist));\n"
    "  if (aInfo.x > 1.5) least = mix(min(least, 3.0), least, uState.y);\n"
    "  float px = clamp(sizeM * uSize.x / dist, least, uSize.y);\n"
    // A small point is flat, so that a far light keeps its strength; a larger one glows.
    "  vInner = mix(0.75, 0.4, clamp((px - 3.0) / 3.0, 0.0, 1.0));\n"
    "  gl_PointSize = px;\n"
    "  float pullM = min(12.0 + 0.6 * dist / uState.w, 0.5 * dist);\n"
    "  vec4 p = uMvp * vec4(aPos + normalize(uEye - aPos) * pullM, 1.0);\n"
    "  p.z -= uSize.w * p.w;\n"
    "  gl_Position = a > 0.004 ? p : vec4(0.0, 0.0, 2.0, 1.0);\n"
    "}\n";

constexpr char kLightFragmentBody[] = "varying vec4 vColor;\n"
                                      "varying float vInner;\n"
                                      "void main() {\n"
                                      "  vec2 d = gl_PointCoord * 2.0 - 1.0;\n"
                                      "  float r = length(d);\n"
                                      "  if (r > 1.0) discard;\n"
                                      "  float a = 1.0 - smoothstep(vInner, 1.0, r);\n"
                                      "  gl_FragColor = vec4(vColor.rgb, vColor.a * a);\n"
                                      "}\n";

float focalPx(const Camera& camera, int viewportH) {
    return static_cast<float>(viewportH) * 0.5f / std::tan(camera.vFovRad() * 0.5f);
}

// Metres from the eye to the nearest point of a cell's box.
double cellDistM(int row, int col, const GeoPos& eye) {
    const double south = row * ObstacleDb::kCellDeg - 90;
    const double west = col * ObstacleDb::kCellDeg - 180;
    const double north = std::clamp(eye.latDeg, south, south + ObstacleDb::kCellDeg);
    const double east = wrap180(eye.lonDeg - (west + 0.5 * ObstacleDb::kCellDeg));
    const double half = 0.5 * ObstacleDb::kCellDeg;
    const double eastDeg = east - std::clamp(east, -half, half);
    return std::hypot((north - eye.latDeg) * kMPerDeg,
                      eastDeg * kMPerDeg * std::cos(degToRad(eye.latDeg)));
}

}  // namespace

std::string LandmarkRenderStats::summary() const {
    char buf[200];
    std::snprintf(buf, sizeof buf,
                  "landmarks: %d cells (%d loaded), %d draws, %d triangles, %d lights, build max "
                  "%.2f ms (%d builds, %d rebuilds)",
                  cellsDrawn, cellsLoaded, drawCalls, triangles, lights, maxBuildMs, builds,
                  rebuilds);
    return buf;
}

Landmarks::~Landmarks() {
    freeAll();
    if (lightVbo_) gl_.DeleteBuffers(1, &lightVbo_);
}

bool Landmarks::init() {
    const std::string meshVs = std::string(fogGlsl()) + kMeshVertexBody;
    if (!meshProgram_.build(gl_, flavor_, meshVs.c_str(), kMeshFragmentBody,
                            {"aPos", "aOffset", "aNormal", "aColor"}))
        return false;
    uMvp_ = meshProgram_.uniform("uMvp");
    uMv_ = meshProgram_.uniform("uMv");
    uUp_ = meshProgram_.uniform("uUp");
    uSun_ = meshProgram_.uniform("uSun");
    uAmbient_ = meshProgram_.uniform("uAmbient");
    uDiffuse_ = meshProgram_.uniform("uDiffuse");
    uView_ = meshProgram_.uniform("uView");
    meshFog_.locate(meshProgram_);

    const std::string lightVs = std::string(fogGlsl()) + kLightVertexBody;
    if (!lightProgram_.build(gl_, flavor_, lightVs.c_str(), kLightFragmentBody, {"aPos", "aInfo"}))
        return false;
    uLMvp_ = lightProgram_.uniform("uMvp");
    uLMv_ = lightProgram_.uniform("uMv");
    uLEye_ = lightProgram_.uniform("uEye");
    uLState_ = lightProgram_.uniform("uState");
    uLSize_ = lightProgram_.uniform("uSize");
    lightFog_.locate(lightProgram_);

    gl_.GenBuffers(1, &lightVbo_);
    cells_.resize(kMaxCells);
    lightVerts_.reserve(kMaxLights);
    return true;
}

void Landmarks::setObstacles(const ObstacleDb* db) {
    if (db == db_) return;
    freeAll();
    db_ = db;
    if (db_) found_.reserve(std::min(db_->size(), kMaxFound));
}

void Landmarks::setTerrain(const TerrainQuery* terrain) {
    if (terrain == terrain_) return;
    freeAll();
    terrain_ = terrain;
}

void Landmarks::setConfig(const LandmarkRenderConfig& config) {
    if (config.rangeM == config_.rangeM && config.kinds == config_.kinds &&
        config.rebuildEveryS == config_.rebuildEveryS)
        return;
    freeAll();
    config_ = config;
}

void Landmarks::freeCell(Cell& cell) {
    for (GpuMesh& m : cell.meshes) {
        gl_.DeleteBuffers(1, &m.vbo);
        gl_.DeleteBuffers(1, &m.ibo);
    }
    if (!cell.meshes.empty()) --stats_.cellsLoaded;
    if (!cell.lights.empty()) lightsChanged_ = true;
    cell.meshes.clear();
    cell.lights.clear();
    cell.grounds.clear();
    cell.used = cell.stale = false;
}

void Landmarks::freeAll() {
    for (Cell& c : cells_)
        if (c.used) freeCell(c);
    lightVerts_.clear();
    lightsChanged_ = false;
    haveScan_ = missing_ = false;
    checkCell_ = 0;
    checkGround_ = 0;
    stats_ = LandmarkRenderStats{};
}

void Landmarks::clearFrame() {
    stats_.cellsDrawn = stats_.meshesDrawn = stats_.triangles = stats_.lights = 0;
    stats_.drawCalls = 0;
}

double Landmarks::wallS() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void Landmarks::upload(Cell& cell) {
    const std::size_t count = scratch_.meshes.size();
    for (std::size_t i = count; i < cell.meshes.size(); ++i) {
        gl_.DeleteBuffers(1, &cell.meshes[i].vbo);
        gl_.DeleteBuffers(1, &cell.meshes[i].ibo);
    }
    cell.meshes.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const LandmarkMesh& from = scratch_.meshes[i];
        GpuMesh& to = cell.meshes[i];
        if (!to.vbo) gl_.GenBuffers(1, &to.vbo);
        if (!to.ibo) gl_.GenBuffers(1, &to.ibo);
        gl_.BindBuffer(GL_ARRAY_BUFFER, to.vbo);
        gl_.BufferData(GL_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(from.verts.size() * sizeof(LandmarkVertex)),
                       from.verts.data(), GL_STATIC_DRAW);
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, to.ibo);
        gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(from.indices.size() * sizeof(std::uint16_t)),
                       from.indices.data(), GL_STATIC_DRAW);
        to.indexCount = static_cast<int>(from.indices.size());
        to.centerM = from.centerM;
        to.radiusM = from.radiusM;
        to.maxHeightM = from.maxHeightM;
    }
}

void Landmarks::build(Cell& cell, bool rebuild) {
    const auto start = std::chrono::steady_clock::now();
    const double south = cell.row * ObstacleDb::kCellDeg - 90;
    const double west = cell.col * ObstacleDb::kCellDeg - 180;
    db_->inBox(south, west, south + ObstacleDb::kCellDeg, west + ObstacleDb::kCellDeg, found_);
    buildLandmarkCell(found_, config_.kinds, *terrain_, scratch_);
    const bool hadMeshes = !cell.meshes.empty();
    upload(cell);
    stats_.cellsLoaded += (cell.meshes.empty() ? 0 : 1) - (hadMeshes ? 1 : 0);
    cell.anchor = scratch_.anchor;
    const Mat3d ned =
        nedToEcef(south + 0.5 * ObstacleDb::kCellDeg, west + 0.5 * ObstacleDb::kCellDeg);
    for (int i = 0; i < 3; ++i) cell.upEcef[i] = static_cast<float>(-ned.m[i][2]);
    cell.lights.assign(scratch_.lights.begin(), scratch_.lights.end());
    cell.grounds.assign(scratch_.grounds.begin(), scratch_.grounds.end());
    cell.stale = false;
    cell.builtAtS = wallS();
    lightsChanged_ = true;

    const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - start;
    stats_.lastBuildMs = took.count();
    stats_.maxBuildMs = std::max(stats_.maxBuildMs, took.count());
    if (rebuild) {
        ++stats_.rebuilds;
        return;
    }
    ++stats_.builds;
    if (!cell.meshes.empty())
        LOG_INFO("landmarks: cell %.2f,%.2f: %zu landmarks, %d triangles in %zu meshes, %zu "
                 "lights, %.2f ms",
                 south, west, cell.grounds.size(), scratch_.triangles(), cell.meshes.size(),
                 cell.lights.size(), took.count());
}

bool Landmarks::loadCells(const GeoPos& eye) {
    scanLatDeg_ = eye.latDeg;
    scanLonDeg_ = eye.lonDeg;
    haveScan_ = true;
    missing_ = false;
    for (Cell& c : cells_)
        if (c.used && cellDistM(c.row, c.col, eye) > kFreeFactor * config_.rangeM) freeCell(c);

    struct Wanted {
        int row, col;
        double distM;
    };
    std::array<Wanted, kMaxCells> wanted{};
    std::size_t count = 0;
    const double latSpan = config_.rangeM / kMPerDeg;
    const double lonSpan = latSpan / std::max(std::cos(degToRad(eye.latDeg)), 0.1);
    const auto index = [](double deg) {
        return static_cast<int>(std::floor(deg / ObstacleDb::kCellDeg));
    };
    const int row0 = std::max(index(eye.latDeg - latSpan + 90), 0);
    const int row1 = std::min(index(eye.latDeg + latSpan + 90), kRows - 1);
    const int col0 = index(eye.lonDeg - lonSpan + 180), col1 = index(eye.lonDeg + lonSpan + 180);
    for (int row = row0; row <= row1; ++row) {
        for (int c = col0; c <= col1 && count < wanted.size(); ++c) {
            const int col = (c % kCols + kCols) % kCols;
            const double distM = cellDistM(row, col, eye);
            if (distM > config_.rangeM) continue;
            const bool held = std::any_of(cells_.begin(), cells_.end(), [&](const Cell& h) {
                return h.used && h.row == row && h.col == col;
            });
            if (!held) wanted[count++] = {row, col, distM};
        }
    }
    std::sort(wanted.begin(), wanted.begin() + static_cast<std::ptrdiff_t>(count),
              [](const Wanted& a, const Wanted& b) { return a.distM < b.distM; });

    bool built = false;
    for (std::size_t i = 0; i < count; ++i) {
        const auto slot =
            std::find_if(cells_.begin(), cells_.end(), [](const Cell& h) { return !h.used; });
        if (slot == cells_.end()) break;
        const double south = wanted[i].row * ObstacleDb::kCellDeg - 90;
        const double west = wanted[i].col * ObstacleDb::kCellDeg - 180;
        db_->inBox(south, west, south + ObstacleDb::kCellDeg, west + ObstacleDb::kCellDeg, found_);
        if (!found_.empty() && built) {
            missing_ = true;  // one build a frame: the next one takes it
            continue;
        }
        slot->used = true;
        slot->row = wanted[i].row;
        slot->col = wanted[i].col;
        if (found_.empty()) continue;  // held empty, so that it is not looked up again
        build(*slot, false);
        built = true;
    }
    return built;
}

void Landmarks::checkGround(const Camera& camera) {
    const GeoPos& eye = camera.eyeGeo();
    const double mPerDegEast = kMPerDeg * std::cos(degToRad(eye.latDeg));
    int left = kGroundChecksPerFrame;
    // Round robin over the grounds of all cells; each cell at most once per call.
    for (int visited = 0; visited <= kMaxCells && left > 0; ++visited) {
        Cell& c = cells_[static_cast<std::size_t>(checkCell_)];
        if (c.used && !c.stale) {
            for (; checkGround_ < c.grounds.size() && left > 0 && !c.stale;
                 ++checkGround_, --left) {
                const LandmarkCell::Ground& g = c.grounds[checkGround_];
                const double distM = std::hypot((g.latDeg - eye.latDeg) * kMPerDeg,
                                                wrap180(g.lonDeg - eye.lonDeg) * mPerDegEast);
                if (std::fabs(terrain_->elevationM(g.latDeg, g.lonDeg) - g.elevM) >
                    std::max(1.0, distM / 400))
                    c.stale = true;
            }
            if (!c.stale && checkGround_ < c.grounds.size()) return;  // go on next frame
        }
        checkGround_ = 0;
        checkCell_ = (checkCell_ + 1) % kMaxCells;
    }
}

void Landmarks::updateCells(const Camera& camera) {
    const GeoPos& eye = camera.eyeGeo();
    bool built = false;
    if (!haveScan_ || missing_ ||
        greatCircleDistM(scanLatDeg_, scanLonDeg_, eye.latDeg, eye.lonDeg) >= kScanMoveM)
        built = loadCells(eye);
    for (Cell& c : cells_)
        if (c.used) c.distM = cellDistM(c.row, c.col, eye);
    checkGround(camera);
    if (!built) {  // the nearest cell whose ground has moved
        const double nowS = wallS();
        Cell* due = nullptr;
        for (Cell& c : cells_)
            if (c.used && c.stale && nowS - c.builtAtS >= config_.rebuildEveryS &&
                (!due || c.distM < due->distM))
                due = &c;
        if (due) build(*due, true);
    }
    if (lightsChanged_) uploadLights();
}

void Landmarks::uploadLights() {
    lightsChanged_ = false;
    lightVerts_.clear();
    haveDayLight_ = false;
    // Nearest cells first, up to the capacity.
    std::array<const Cell*, kMaxCells> lit{};
    std::size_t count = 0;
    for (const Cell& c : cells_)
        if (c.used && !c.lights.empty()) lit[count++] = &c;
    std::sort(lit.begin(), lit.begin() + static_cast<std::ptrdiff_t>(count),
              [](const Cell* a, const Cell* b) { return a->distM < b->distM; });
    if (count == 0) return;
    lightAnchor_ = lit[0]->anchor;
    for (std::size_t i = 0; i < count; ++i) {
        const Cell& c = *lit[i];
        const double shift[3] = {c.anchor.x - lightAnchor_.x, c.anchor.y - lightAnchor_.y,
                                 c.anchor.z - lightAnchor_.z};
        for (const LandmarkLight& light : c.lights) {
            if (lightVerts_.size() >= kMaxLights) break;
            LightVertex v{};
            for (std::size_t k = 0; k < 3; ++k)
                v.posM[k] = static_cast<float>(light.posM[k] + shift[k]);
            v.info[0] = static_cast<std::uint8_t>(light.mode);
            v.info[1] = static_cast<std::uint8_t>(light.phase * 255);
            v.info[2] = light.byDay ? 1 : 0;
            v.info[3] = light.byNight ? 1 : 0;
            haveDayLight_ = haveDayLight_ || light.byDay;
            lightVerts_.push_back(v);
        }
    }
    gl_.BindBuffer(GL_ARRAY_BUFFER, lightVbo_);
    gl_.BufferData(GL_ARRAY_BUFFER,
                   static_cast<GLsizeiptr>(lightVerts_.size() * sizeof(LightVertex)),
                   lightVerts_.data(), GL_STATIC_DRAW);
}

void Landmarks::drawMeshes(const Camera& camera, int viewportH, const Atmosphere& atmosphere) {
    static_assert(sizeof(LandmarkVertex) == 32, "vertex layout");
    struct Visible {
        const Cell* cell;
        const GpuMesh* mesh;
    };
    std::array<Visible, 2 * kMaxCells> visible{};
    std::size_t count = 0;

    const float focal = focalPx(camera, viewportH);
    const double tanY = std::tan(camera.vFovRad() * 0.5);
    const double tanX = tanY * camera.aspect();
    const double sideX = std::sqrt(1 + tanX * tanX), sideY = std::sqrt(1 + tanY * tanY);
    const double maxM = std::min(config_.rangeM, static_cast<double>(atmosphere.fog().visibilityM));
    const Ecef& eye = camera.eyeEcef();
    for (const Cell& c : cells_) {
        if (!c.used) continue;
        for (const GpuMesh& m : c.meshes) {
            const Vec3d from{c.anchor.x + m.centerM[0] - eye.x, c.anchor.y + m.centerM[1] - eye.y,
                             c.anchor.z + m.centerM[2] - eye.z};
            const double distM = std::sqrt(from.x * from.x + from.y * from.y + from.z * from.z);
            const double nearestM = std::max(distM - m.radiusM, 1.0);
            if (nearestM > maxM || m.maxHeightM * focal / nearestM < kMinPx) continue;
            // The sphere against the view; the margin is for parts widened in the shader.
            const Vec3d v = camera.ecefToEye() * from;
            const double r = m.radiusM + 0.002 * distM;
            const double depth = -v.z;
            if (depth + r < camera.nearM() || std::fabs(v.x) - depth * tanX > r * sideX ||
                std::fabs(v.y) - depth * tanY > r * sideY)
                continue;
            if (count < visible.size()) visible[count++] = {&c, &m};
        }
    }
    if (count == 0) return;
    // Nearest cell first; the meshes of one cell stay together.
    std::sort(visible.begin(), visible.begin() + static_cast<std::ptrdiff_t>(count),
              [](const Visible& a, const Visible& b) {
                  if (a.cell->distM != b.cell->distM) return a.cell->distM < b.cell->distM;
                  return a.cell != b.cell ? a.cell < b.cell : a.mesh < b.mesh;
              });

    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);
    gl_.DepthMask(1);
    gl_.Disable(GL_BLEND);
    gl_.Enable(GL_CULL_FACE);  // closed pieces, CCW outside
    meshProgram_.use();
    meshFog_.set(gl_, atmosphere.fog());
    const LightParams& light = atmosphere.light();
    gl_.Uniform3f(uSun_, light.sunDirEcef[0], light.sunDirEcef[1], light.sunDirEcef[2]);
    gl_.Uniform3f(uAmbient_, light.ambientRgb[0] + light.moonRgb[0],
                  light.ambientRgb[1] + light.moonRgb[1], light.ambientRgb[2] + light.moonRgb[2]);
    gl_.Uniform3f(uDiffuse_, light.diffuseRgb[0], light.diffuseRgb[1], light.diffuseRgb[2]);
    gl_.Uniform3f(uView_, focal, static_cast<float>(config_.rangeM), light.nightFactor);
    for (GLuint i = 0; i < 4; ++i) gl_.EnableVertexAttribArray(i);

    constexpr GLsizei kStride = sizeof(LandmarkVertex);
    const auto at = [](std::size_t offset) { return reinterpret_cast<const void*>(offset); };
    const Cell* bound = nullptr;
    for (std::size_t i = 0; i < count; ++i) {
        const Cell& c = *visible[i].cell;
        const GpuMesh& m = *visible[i].mesh;
        const int triangles = m.indexCount / 3;
        if (stats_.triangles + triangles > kMaxTrianglesDrawn) continue;
        if (&c != bound) {
            if (stats_.cellsDrawn == kMaxCellsDrawn) break;
            bound = &c;
            ++stats_.cellsDrawn;
            const Mat4 mv = camera.modelView(c.anchor);
            const Mat4 mvp = camera.projection() * mv;
            gl_.UniformMatrix4fv(uMvp_, 1, 0, mvp.m);
            gl_.UniformMatrix4fv(uMv_, 1, 0, mv.m);
            gl_.Uniform3f(uUp_, c.upEcef[0], c.upEcef[1], c.upEcef[2]);
        }
        gl_.BindBuffer(GL_ARRAY_BUFFER, m.vbo);
        gl_.VertexAttribPointer(0, 4, GL_FLOAT, 0, kStride, at(offsetof(LandmarkVertex, posM)));
        gl_.VertexAttribPointer(1, 4, kGlShort, 0, kStride, at(offsetof(LandmarkVertex, offset)));
        gl_.VertexAttribPointer(2, 4, GL_BYTE, 1, kStride, at(offsetof(LandmarkVertex, normal)));
        gl_.VertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, 1, kStride,
                                at(offsetof(LandmarkVertex, rgba)));
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
        gl_.DrawElements(GL_TRIANGLES, m.indexCount, GL_UNSIGNED_SHORT, nullptr);
        ++stats_.drawCalls;
        ++stats_.meshesDrawn;
        stats_.triangles += triangles;
    }
    for (GLuint i = 0; i < 4; ++i) gl_.DisableVertexAttribArray(i);
    gl_.Disable(GL_CULL_FACE);
}

void Landmarks::drawLights(const Camera& camera, int viewportH, const Atmosphere& atmosphere,
                           double clockS) {
    if (lightVerts_.empty()) return;
    const double elevDeg = radToDeg(atmosphere.sun().elevationRad);
    const float night = trafficLightsOn(static_cast<float>(elevDeg));
    if (night <= 0 && !haveDayLight_) return;
    // As the airports' lights: they bloom a little at night and carry further through the haze.
    const double t = std::clamp((elevDeg + 6.0) / 16.0, 0.0, 1.0);
    const auto dayF = static_cast<float>(t * t * (3.0 - 2.0 * t));
    const float focal = focalPx(camera, viewportH);
    const auto clock = static_cast<float>(std::fmod(clockS, kLightPeriodS) / kLightPeriodS);

    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);
    gl_.DepthMask(0);
    gl_.Disable(GL_CULL_FACE);
    gl_.Enable(GL_BLEND);
    gl_.BlendFunc(GL_SRC_ALPHA, kGlOne);
    lightProgram_.use();
    lightFog_.set(gl_, atmosphere.fog());
    const Mat4 mv = camera.modelView(lightAnchor_);
    const Mat4 mvp = camera.projection() * mv;
    gl_.UniformMatrix4fv(uLMvp_, 1, 0, mvp.m);
    gl_.UniformMatrix4fv(uLMv_, 1, 0, mv.m);
    float toAnchor[3];
    camera.anchorOffset(lightAnchor_, toAnchor);
    gl_.Uniform3f(uLEye_, -toAnchor[0], -toAnchor[1], -toAnchor[2]);
    gl_.Uniform4f(uLState_, clock, night, static_cast<float>(config_.rangeM), focal);
    gl_.Uniform4f(uLSize_, focal * (1.6f - 0.6f * dayF), kMaxPointPx, 0.2f + 0.3f * dayF,
                  kPointDepthBias);
    if (flavor_ == GlFlavor::Desktop21) {
        gl_.Enable(kGlProgramPointSize);
        gl_.Enable(kGlPointSprite);
    }
    gl_.BindBuffer(GL_ARRAY_BUFFER, lightVbo_);
    constexpr GLsizei kStride = sizeof(LightVertex);
    for (GLuint i = 0; i < 2; ++i) gl_.EnableVertexAttribArray(i);
    gl_.VertexAttribPointer(0, 3, GL_FLOAT, 0, kStride, nullptr);
    gl_.VertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, 0, kStride,
                            reinterpret_cast<const void*>(offsetof(LightVertex, info)));
    gl_.DrawArrays(GL_POINTS, 0, static_cast<GLsizei>(lightVerts_.size()));
    ++stats_.drawCalls;
    stats_.lights = static_cast<int>(lightVerts_.size());
    for (GLuint i = 0; i < 2; ++i) gl_.DisableVertexAttribArray(i);
    gl_.DepthMask(1);
    gl_.Disable(GL_BLEND);
}

void Landmarks::render(const Camera& camera, int viewportH, const Atmosphere& atmosphere,
                       double clockS) {
    clearFrame();
    if (!db_ || db_->empty() || !terrain_ || !lightProgram_.valid()) return;
    updateCells(camera);
    drawMeshes(camera, viewportH, atmosphere);
    drawLights(camera, viewportH, atmosphere, clockS);
}

}  // namespace fsim::world

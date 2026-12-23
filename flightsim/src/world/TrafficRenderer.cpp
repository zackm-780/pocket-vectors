#include "world/TrafficRenderer.h"

#include <string>

#include "core/Units.h"

namespace fsim::world {
using namespace fsim::gfx;  // GL constants

namespace {

// Constants missing from gfx/GlApi.h (as in AirportRenderer.cpp).
constexpr GLenum kGlOne = 1;
constexpr GLenum kGlProgramPointSize = 0x8642;  // desktop only; always on in ES2
constexpr GLenum kGlPointSprite = 0x8861;       // desktop only; always on in ES2

// Three plain paint schemes, by id: white, cream, pale blue.
constexpr float kTints[3][3] = {{1.0f, 1.0f, 1.0f}, {1.0f, 0.92f, 0.78f}, {0.78f, 0.87f, 1.0f}};

// The chase model's flat shading (ExternalView.cpp) with a tint and the airports' fog (in the
// vertex stage only, so no uniform appears in both stages).
constexpr char kModelVertexBody[] = "attribute vec3 aPos;\n"
                                    "attribute vec3 aNormal;\n"
                                    "attribute vec3 aColor;\n"
                                    "uniform mat4 uMvp;\n"
                                    "uniform mat4 uMv;\n"
                                    "uniform vec3 uSun;\n"
                                    "uniform vec3 uAmbient;\n"
                                    "uniform vec3 uDiffuse;\n"
                                    "uniform vec3 uTint;\n"
                                    "varying vec3 vColor;\n"
                                    "void main() {\n"
                                    "  vec4 e = uMv * vec4(aPos, 1.0);\n"
                                    "  float d = max(dot(aNormal, uSun), 0.0);\n"
                                    "  vec3 lit = aColor * uTint * (uAmbient + uDiffuse * d);\n"
                                    "  vColor = fsimApplyFog(lit, length(e.xyz));\n"
                                    "  gl_Position = uMvp * vec4(aPos, 1.0);\n"
                                    "}\n";

constexpr char kModelFragmentBody[] = "varying vec3 vColor;\n"
                                      "void main() { gl_FragColor = vec4(vColor, 1.0); }\n";

// Dots and lights: round points, premultiplied. Small ones are flat (a 2 px dot keeps its
// strength), larger ones glow.
constexpr char kSpriteVertexBody[] = "attribute vec3 aPos;\n"
                                     "attribute vec4 aColor;\n"
                                     "attribute float aSize;\n"
                                     "uniform mat4 uMvp;\n"
                                     "varying vec4 vColor;\n"
                                     "varying float vInner;\n"
                                     "void main() {\n"
                                     "  vColor = aColor;\n"
                                     "  vInner = aSize < 4.0 ? 0.75 : 0.3;\n"
                                     "  gl_PointSize = aSize;\n"
                                     "  gl_Position = uMvp * vec4(aPos, 1.0);\n"
                                     "}\n";

constexpr char kSpriteFragmentBody[] = "varying vec4 vColor;\n"
                                       "varying float vInner;\n"
                                       "void main() {\n"
                                       "  vec2 d = gl_PointCoord * 2.0 - 1.0;\n"
                                       "  float r = length(d);\n"
                                       "  if (r > 1.0) discard;\n"
                                       "  vec4 c = vColor * (1.0 - smoothstep(vInner, 1.0, r));\n"
                                       // A halo's faint rim writes no depth.
                                       "  if (max(max(c.r, c.g), max(c.b, c.a)) < 0.03) discard;\n"
                                       "  gl_FragColor = c;\n"
                                       "}\n";

}  // namespace

TrafficRenderer::~TrafficRenderer() {
    for (auto& byGear : meshes_)
        for (Mesh& m : byGear)
            if (m.vbo != 0) gl_.DeleteBuffers(1, &m.vbo);
    for (GLuint& vbo : spriteVbos_)
        if (vbo != 0) gl_.DeleteBuffers(1, &vbo);
}

bool TrafficRenderer::init() {
    const std::string modelVs = std::string(fogGlsl()) + kModelVertexBody;
    if (!modelProgram_.build(gl_, flavor_, modelVs.c_str(), kModelFragmentBody,
                             {"aPos", "aNormal", "aColor"}))
        return false;
    uMvp_ = modelProgram_.uniform("uMvp");
    uMv_ = modelProgram_.uniform("uMv");
    uSun_ = modelProgram_.uniform("uSun");
    uAmbient_ = modelProgram_.uniform("uAmbient");
    uDiffuse_ = modelProgram_.uniform("uDiffuse");
    uTint_ = modelProgram_.uniform("uTint");
    fog_.locate(modelProgram_);
    if (!spriteProgram_.build(gl_, flavor_, kSpriteVertexBody, kSpriteFragmentBody,
                              {"aPos", "aColor", "aSize"}))
        return false;
    uSpriteMvp_ = spriteProgram_.uniform("uMvp");
    for (GLuint& vbo : spriteVbos_) {
        gl_.GenBuffers(1, &vbo);
        gl_.BindBuffer(GL_ARRAY_BUFFER, vbo);
        gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(sizeof(sprites_)), nullptr,
                       GL_DYNAMIC_DRAW);
    }
    ready_ = true;
    return true;
}

void TrafficRenderer::setTypes(const std::vector<ExternalModelKind>& kindByType) {
    kinds_ = kindByType;
    if (!ready_) return;
    std::vector<float> verts;  // only while the meshes are built
    for (const ExternalModelKind kind : kinds_) {
        buildMesh(kind, false, verts);
        buildMesh(kind, true, verts);
    }
}

// The template's own span and CG height; the draw scales it to the type's span.
void TrafficRenderer::buildMesh(ExternalModelKind kind, bool gearDown, std::vector<float>& verts) {
    Mesh& m = meshes_[static_cast<size_t>(kind)][gearDown ? 1 : 0];
    if (m.vbo != 0) return;
    ExternalModelParams p;
    p.kind = kind;
    p.engineCount = kind == ExternalModelKind::Single ? 1 : 2;  // one mesh per kind
    p.gearNorm = gearDown ? 1.0f : 0.0f;
    const ExternalModelInfo info = buildExternalModel(p, verts);
    m.vertexCount = static_cast<int>(verts.size() / kExternalVertexFloats);
    m.triangles = info.triangles;
    m.spanM = info.spanM;
    gl_.GenBuffers(1, &m.vbo);
    gl_.BindBuffer(GL_ARRAY_BUFFER, m.vbo);
    gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(float)),
                   verts.data(), GL_STATIC_DRAW);
}

void TrafficRenderer::render(const Camera& camera, int /*viewportW*/, int viewportH,
                             const TrafficDrawInputs& inputs, int maxModels,
                             const Atmosphere& atmosphere, const CloudDeck& clouds, double clockS) {
    clearFrame();
    if (!ready_) return;
    buildDrawList(inputs, camera, viewportH, atmosphere.fog().visibilityM, clouds, maxModels,
                  memory_, list_);
    TrafficSpriteLook look;
    look.fogDensityPerM = atmosphere.fog().densityPerM;
    look.lightsOn = trafficLightsOn(static_cast<float>(radToDeg(atmosphere.sun().elevationRad)));
    look.nightFactor = atmosphere.light().nightFactor;
    look.clockS = clockS;
    int cloudSprites = 0;
    const int sprites = buildTrafficSprites(inputs, list_, camera, viewportH, look, sprites_.data(),
                                            kMaxTrafficSprites, &cloudSprites);
    stats_.dots = list_.count - list_.modelCount;
    if (list_.modelCount == 0 && sprites == 0) return;

    if (sprites > 0) {
        frameVbo_ = spriteVbos_[static_cast<size_t>(vboNext_)];
        vboNext_ = (vboNext_ + 1) % kSpriteVboRing;
        gl_.BindBuffer(GL_ARRAY_BUFFER, frameVbo_);
        gl_.BufferSubData(GL_ARRAY_BUFFER, 0,
                          static_cast<GLsizeiptr>(sprites) *
                              static_cast<GLsizeiptr>(sizeof(TrafficSprite)),
                          sprites_.data());
        stats_.sprites = sprites;
        lateFirst_ = cloudSprites;
        lateCount_ = sprites - cloudSprites;
    }
    if (list_.modelCount > 0) drawModels(camera, inputs, atmosphere);
    if (cloudSprites > 0) drawSprites(camera, 0, cloudSprites, true);
}

void TrafficRenderer::renderAfterClouds(const Camera& camera) {
    if (lateCount_ == 0) return;
    drawSprites(camera, lateFirst_, lateCount_, false);
    lateCount_ = 0;
}

void TrafficRenderer::drawModels(const Camera& camera, const TrafficDrawInputs& inputs,
                                 const Atmosphere& atmosphere) {
    const LightParams& light = atmosphere.light();
    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);
    gl_.DepthMask(1);
    gl_.Disable(GL_BLEND);
    gl_.Enable(GL_CULL_FACE);  // closed convex pieces, CCW outside
    modelProgram_.use();
    fog_.set(gl_, atmosphere.fog());
    gl_.Uniform3f(uAmbient_, light.ambientRgb[0] + light.moonRgb[0],
                  light.ambientRgb[1] + light.moonRgb[1], light.ambientRgb[2] + light.moonRgb[2]);
    gl_.Uniform3f(uDiffuse_, light.diffuseRgb[0], light.diffuseRgb[1], light.diffuseRgb[2]);
    constexpr int kStride = kExternalVertexFloats * sizeof(float);
    for (GLuint i = 0; i < 3; ++i) gl_.EnableVertexAttribArray(i);
    for (int n = 0; n < list_.modelCount; ++n) {
        const TrafficDrawInput& in =
            inputs[static_cast<size_t>(list_.items[static_cast<size_t>(n)].input)];
        if (in.typeIndex < 0 || in.typeIndex >= typeCount()) continue;
        const ExternalModelKind kind = kinds_[static_cast<size_t>(in.typeIndex)];
        const Mesh& m = meshes_[static_cast<size_t>(kind)][in.pose.gearDown ? 1 : 0];
        if (m.vertexCount == 0) continue;

        // As ExternalView::render, with a uniform scale: eye = R * s * (v + bodyToEcef^T t / s).
        const Mat3d bodyToEcef =
            nedToEcef(in.pose.latDeg, in.pose.lonDeg) *
            bodyToNed(in.pose.rollRad, in.pose.pitchRad, in.pose.headingTrueRad);
        GeoPos geo;
        geo.latDeg = in.pose.latDeg;
        geo.lonDeg = in.pose.lonDeg;
        geo.altMslM = ftToM(in.pose.altMslFt);
        float t[3];
        camera.anchorOffset(geodeticToEcef(geo), t);  // aircraft - eye, ECEF axes
        const Mat3d ecefToBody = transpose(bodyToEcef);
        const Vec3d tb = ecefToBody * Vec3d{t[0], t[1], t[2]};
        const double scale = in.wingspanM / m.spanM;
        const float tBody[3] = {static_cast<float>(tb.x / scale), static_cast<float>(tb.y / scale),
                                static_cast<float>(tb.z / scale)};
        Mat3d rot = camera.ecefToEye() * bodyToEcef;
        for (auto& row : rot.m)
            for (double& v : row) v *= scale;
        const Mat4 mv = Mat4::rotationOfTranslated(rot, tBody);
        const Mat4 mvp = camera.projection() * mv;
        const Vec3d sun =
            ecefToBody * Vec3d{light.sunDirEcef[0], light.sunDirEcef[1], light.sunDirEcef[2]};
        const float* tint = kTints[in.id % 3];

        gl_.UniformMatrix4fv(uMvp_, 1, 0, mvp.m);
        gl_.UniformMatrix4fv(uMv_, 1, 0, mv.m);
        gl_.Uniform3f(uSun_, static_cast<float>(sun.x), static_cast<float>(sun.y),
                      static_cast<float>(sun.z));
        gl_.Uniform3f(uTint_, tint[0], tint[1], tint[2]);
        gl_.BindBuffer(GL_ARRAY_BUFFER, m.vbo);
        for (GLuint i = 0; i < 3; ++i)
            gl_.VertexAttribPointer(
                i, 3, GL_FLOAT, 0, kStride,
                reinterpret_cast<const void*>(static_cast<size_t>(i) * 3 * sizeof(float)));
        gl_.DrawArrays(GL_TRIANGLES, 0, m.vertexCount);
        ++stats_.drawCalls;
        ++stats_.models;
        stats_.triangles += m.triangles;
    }
    for (GLuint i = 0; i < 3; ++i) gl_.DisableVertexAttribArray(i);
    gl_.Disable(GL_CULL_FACE);
}

// Before the clouds depth is written, so that a second layer behind an aircraft does not paint over
// its dot.
void TrafficRenderer::drawSprites(const Camera& camera, int first, int count, bool writeDepth) {
    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);
    gl_.DepthMask(writeDepth ? 1 : 0);
    gl_.Disable(GL_CULL_FACE);
    gl_.BindBuffer(GL_ARRAY_BUFFER, frameVbo_);
    spriteProgram_.use();
    const float origin[3] = {0, 0, 0};  // the positions are from the eye
    const Mat4 mvp = camera.projection() * Mat4::rotationOfTranslated(camera.ecefToEye(), origin);
    gl_.UniformMatrix4fv(uSpriteMvp_, 1, 0, mvp.m);
    if (flavor_ == GlFlavor::Desktop21) {
        gl_.Enable(kGlProgramPointSize);
        gl_.Enable(kGlPointSprite);
    }
    gl_.Enable(GL_BLEND);
    gl_.BlendFunc(kGlOne, GL_ONE_MINUS_SRC_ALPHA);
    constexpr GLsizei kStride = sizeof(TrafficSprite);
    for (GLuint i = 0; i < 3; ++i) gl_.EnableVertexAttribArray(i);
    gl_.VertexAttribPointer(0, 3, GL_FLOAT, 0, kStride,
                            reinterpret_cast<const void*>(offsetof(TrafficSprite, posM)));
    gl_.VertexAttribPointer(1, 4, GL_FLOAT, 0, kStride,
                            reinterpret_cast<const void*>(offsetof(TrafficSprite, rgba)));
    gl_.VertexAttribPointer(2, 1, GL_FLOAT, 0, kStride,
                            reinterpret_cast<const void*>(offsetof(TrafficSprite, sizePx)));
    gl_.DrawArrays(GL_POINTS, first, count);
    ++stats_.drawCalls;
    for (GLuint i = 0; i < 3; ++i) gl_.DisableVertexAttribArray(i);
    gl_.Disable(GL_BLEND);
    gl_.DepthMask(1);
}

}  // namespace fsim::world

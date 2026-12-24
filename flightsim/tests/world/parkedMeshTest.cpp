// A6: the parked aircraft of an airport as one mesh, and how the renderer draws it. No GL context.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

#include "core/Units.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"
#include "world/ParkedMesh.h"
#include "world/TrafficRenderer.h"

using namespace fsim;
using namespace fsim::world;
using fsim::test::allocationCount;
using fsim::traffic::ParkedAircraft;
using fsim::traffic::ParkedGroup;
using fsim::traffic::test::shippedTypes;
using fsim::traffic::test::typeIndex;

namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr size_t kStride = kExternalVertexFloats;

ParkedAircraft standing(double eastM, double northM, double headingDeg, int type) {
    ParkedAircraft a;
    a.typeIndex = type;
    a.pose.latDeg = 45 + northM / kMPerDeg;
    a.pose.lonDeg = -122 + eastM / (kMPerDeg * std::cos(degToRad(45.0)));
    a.pose.altMslFt = 100;
    a.pose.headingTrueRad = static_cast<float>(degToRad(headingDeg));
    a.pose.onGround = a.pose.gearDown = true;
    return a;
}

// A group around 45 N 122 W, without TrafficSystem: the middle is where the caller says.
ParkedGroup groupOf(std::initializer_list<ParkedAircraft> list, std::uint32_t revision = 1) {
    ParkedGroup g;
    g.latDeg = 45;
    g.lonDeg = -122;
    g.altMslFt = 100;
    g.radiusM = 100;
    g.revision = revision;
    for (const ParkedAircraft& a : list) g.aircraft[static_cast<size_t>(g.count++)] = a;
    return g;
}

// Type 0 a Cessna-sized single, type 1 an airliner.
struct Models {
    std::array<std::vector<float>, 2> meshes;
    std::array<ParkedModel, 2> models;
    std::array<ExternalModelInfo, 2> info;

    Models() {
        const ExternalModelKind kinds[2] = {ExternalModelKind::Single, ExternalModelKind::Airliner};
        const float spanM[2] = {11.0f, 28.9f};
        for (size_t i = 0; i < 2; ++i) {
            info[i] = buildTrafficTemplate(kinds[i], true, meshes[i]);
            models[i] = {&meshes[i], info[i].spanM, spanM[i]};
        }
    }
    std::vector<float> build(const ParkedGroup& g) const {
        std::vector<float> out;
        buildParkedMesh(g, models.data(), 2, out);
        return out;
    }
};

struct Box {
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
};
Box boxOf(const std::vector<float>& mesh) {
    Box b;
    for (size_t v = 0; v < mesh.size(); v += kStride)
        for (size_t c = 0; c < 3; ++c) {
            b.lo[c] = std::min(b.lo[c], mesh[v + c]);
            b.hi[c] = std::max(b.hi[c], mesh[v + c]);
        }
    return b;
}

// A GlApi that keeps what is uploaded, and for each triangle draw the buffer and uMv.
struct FakeGl {
    struct Draw {
        std::vector<float> verts;
        std::array<float, 16> mv;
    };
    static inline std::map<gfx::GLuint, std::vector<float>> buffers;
    static inline std::vector<Draw> draws;
    static inline gfx::GLuint bound = 0, nextName = 1;
    static inline std::array<float, 16> mv{};
    static inline int uploads = 0, made = 0, deleted = 0;
    static inline bool keep = true;  // off: nothing is copied, for counting allocations
};

gfx::GlApi fakeGl() {
    using namespace fsim::gfx;
    FakeGl::buffers.clear();
    FakeGl::draws.clear();
    FakeGl::uploads = FakeGl::made = FakeGl::deleted = 0;
    FakeGl::keep = true;
    GlApi api;
    api.Enable = api.Disable = api.DepthFunc = [](GLenum) {};
    api.DepthMask = [](GLboolean) {};
    api.BlendFunc = [](GLenum, GLenum) {};
    api.GenBuffers = [](GLsizei n, GLuint* b) {
        FakeGl::made += n;
        for (GLsizei i = 0; i < n; ++i) b[i] = FakeGl::nextName++;
    };
    api.DeleteBuffers = [](GLsizei n, const GLuint*) { FakeGl::deleted += n; };
    api.BindBuffer = [](GLenum, GLuint b) { FakeGl::bound = b; };
    api.BufferData = [](GLenum, GLsizeiptr size, const void* data, GLenum usage) {
        if (usage != GL_STATIC_DRAW) return;
        ++FakeGl::uploads;
        const float* f = static_cast<const float*>(data);
        FakeGl::buffers[FakeGl::bound].assign(f, f + size / static_cast<GLsizeiptr>(sizeof(float)));
    };
    api.BufferSubData = [](GLenum, GLintptr, GLsizeiptr, const void*) {};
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
    api.UseProgram = [](GLuint) {};
    api.DeleteProgram = [](GLuint) {};
    api.GetUniformLocation = [](GLuint, const GLchar* name) -> GLint {
        return std::string(name) == "uMv" ? 7 : 0;
    };
    api.Uniform1f = [](GLint, GLfloat) {};
    api.Uniform3f = [](GLint, GLfloat, GLfloat, GLfloat) {};
    api.UniformMatrix4fv = [](GLint at, GLsizei, GLboolean, const GLfloat* m) {
        if (at == 7) std::copy(m, m + 16, FakeGl::mv.begin());
    };
    api.EnableVertexAttribArray = api.DisableVertexAttribArray = [](GLuint) {};
    api.VertexAttribPointer = [](GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {};
    api.DrawArrays = [](GLenum mode, GLint, GLsizei) {
        if (mode == GL_TRIANGLES && FakeGl::keep)
            FakeGl::draws.push_back({FakeGl::buffers[FakeGl::bound], FakeGl::mv});
    };
    return api;
}

// The vertex at `v` of a drawn buffer, in eye axes (column-major mv).
Vec3d inEye(const FakeGl::Draw& d, size_t v) {
    const float* p = &d.verts[v];
    const auto& m = d.mv;
    auto row = [&](size_t r) {
        return double(m[r]) * p[0] + double(m[4 + r]) * p[1] + double(m[8 + r]) * p[2] + m[12 + r];
    };
    return {row(0), row(1), row(2)};
}

// Level, looking north, 4 m above the field, southM south of 45 N 122 W and eastM east of it.
gfx::Camera cameraAt(double eastM, double southM, double headingDeg = 0) {
    AircraftState s;
    const ParkedAircraft where = standing(eastM, -southM, 0, 0);
    s.latDeg = where.pose.latDeg;
    s.lonDeg = where.pose.lonDeg;
    s.altMslFt = 100 + mToFt(4);
    s.headingTrueRad = static_cast<float>(degToRad(headingDeg));
    s.eyeBodyM[0] = s.eyeBodyM[1] = s.eyeBodyM[2] = 0;
    gfx::Camera camera;
    camera.setViewport(640, 480);
    camera.setPoseFromAircraft(s);
    return camera;
}

const std::vector<ExternalModelKind> kKinds = {ExternalModelKind::Single,
                                               ExternalModelKind::Airliner};
const std::vector<float> kSpansM = {11.0f, 28.9f};

}  // namespace

TEST_CASE("traffic parked mesh: every aircraft, wheels on the ground, nose to the heading") {
    const Models m;
    const std::vector<float> one = m.build(groupOf({standing(0, 0, 90, 1)}));
    REQUIRE(one.size() == m.meshes[1].size());
    const double scale = 28.9 / m.info[1].spanM;
    const Box box = boxOf(one);
    CHECK(box.hi[0] == doctest::Approx(m.info[1].maxXM * scale).epsilon(0.001));  // nose east
    CHECK(box.lo[0] == doctest::Approx(m.info[1].minXM * scale).epsilon(0.001));
    CHECK(box.hi[1] - box.lo[1] == doctest::Approx(28.9).epsilon(0.001));  // wings north-south
    CHECK(std::fabs(box.lo[2]) < 0.01f);
    CHECK(box.hi[2] > 5.0f);

    const std::vector<float> both =
        m.build(groupOf({standing(0, 0, 90, 1), standing(50, 0, 0, 0)}));
    CHECK(both.size() == m.meshes[1].size() + m.meshes[0].size());
    CHECK(m.build(groupOf({})).empty());
    // A type without a model is left out.
    CHECK(m.build(groupOf({standing(0, 0, 0, 7), standing(0, 0, 0, 0)})).size() ==
          m.meshes[0].size());
}

TEST_CASE("traffic parked mesh: at most 8,000 triangles, whole aircraft only") {
    const Models m;
    ParkedGroup g = groupOf({});
    for (; g.count < traffic::kMaxParked; ++g.count)
        g.aircraft[static_cast<size_t>(g.count)] = standing(40.0 * g.count, 0, 0, 1);
    const std::vector<float> mesh = m.build(g);
    const size_t each = m.meshes[1].size(), most = traffic::kMaxParkedTriangles * 3 * kStride;
    REQUIRE(24 * each > most);  // or there is nothing to cap
    CHECK(mesh.size() == most / each * each);
    // A smaller one still finds room behind the airliners that do not.
    g.aircraft[23] = standing(0, 60, 0, 0);
    if (most % each >= m.meshes[0].size())
        CHECK(m.build(g).size() == mesh.size() + m.meshes[0].size());
    else
        CHECK(m.build(g).size() == mesh.size());
}

TEST_CASE("traffic parked mesh: each in its own paint, whoever else stands there") {
    const Models m;
    ParkedAircraft a = standing(0, 0, 0, 0), b = standing(20, 0, 0, 0), c = standing(40, 0, 0, 0);
    a.paint = 0;
    b.paint = 1;
    c.paint = 5;  // any number: scheme 2
    const std::vector<float> mesh = m.build(groupOf({a, b, c}));
    const size_t each = m.meshes[0].size();
    REQUIRE(mesh.size() == 3 * each);
    for (size_t i = 0; i < 3; ++i)
        for (size_t k = 0; k < 3; ++k)
            CHECK(mesh[i * each + 6 + k] ==
                  doctest::Approx(m.meshes[0][6 + k] * kTrafficTints[i][k]));
    CHECK(mesh[8] != mesh[each + 8]);
    CHECK(mesh[each + 8] != mesh[2 * each + 8]);

    // The first leaves: the others keep their colours.
    const std::vector<float> two = m.build(groupOf({b, c}));
    REQUIRE(two.size() == 2 * each);
    for (size_t i = 0; i < 2; ++i)
        for (size_t k = 0; k < 3; ++k) CHECK(two[i * each + 6 + k] == mesh[(i + 1) * each + 6 + k]);
}

TEST_CASE("traffic parked mesh: drawn where a moving model is, 3 km from the middle") {
    const gfx::GlApi api = fakeGl();
    TrafficRenderer renderer(api, gfx::GlFlavor::Es2);
    REQUIRE(renderer.init());
    renderer.setTypes(kKinds, kSpansM);

    const ParkedAircraft a = standing(2000, 2236, 37, 1);  // 3 km from the group's middle
    const gfx::Camera camera = cameraAt(2000, -2036);      // 200 m south of it
    const Atmosphere atmosphere;
    TrafficDrawInputs moving{};
    moving[0] = {1, 1, kSpansM[1], a.pose};
    renderer.render(camera, 640, 480, moving, 4, atmosphere, {}, 0);
    REQUIRE(renderer.stats().models == 1);
    ParkedGroup g = groupOf({a});
    g.radiusM = 3100;
    renderer.renderParked(camera, 480, &g, 1, atmosphere);
    REQUIRE(FakeGl::draws.size() == 2);
    const FakeGl::Draw &model = FakeGl::draws[0], &parked = FakeGl::draws[1];
    REQUIRE(model.verts.size() == parked.verts.size());
    double worstM = 0;
    for (size_t v = 0; v < model.verts.size(); v += kStride) {
        const Vec3d p = inEye(model, v), q = inEye(parked, v);
        worstM = std::max(worstM, std::hypot(p.x - q.x, p.y - q.y, p.z - q.z));
    }
    CHECK(worstM < 0.05);
    CHECK(renderer.stats().drawCalls >= 2);
}

TEST_CASE("traffic parked mesh: one draw an airport, uploaded only when it changes") {
    const gfx::GlApi api = fakeGl();
    {
        TrafficRenderer renderer(api, gfx::GlFlavor::Desktop21);
        REQUIRE(renderer.init());
        renderer.setTypes(kKinds, kSpansM);
        const int typeUploads = FakeGl::uploads, typeBuffers = FakeGl::made;
        const gfx::Camera camera = cameraAt(0, 200);
        const Atmosphere atmosphere;
        std::array<ParkedGroup, 3> groups{groupOf({standing(0, 0, 0, 0), standing(30, 0, 0, 1)}),
                                          groupOf({}), groupOf({standing(-30, 0, 0, 0)})};
        auto frame = [&] {
            renderer.clearFrame();
            renderer.renderParked(camera, 480, groups.data(), 3, atmosphere);
            return renderer.stats();
        };
        const TrafficRenderStats first = frame();
        CHECK(first.drawCalls == 2);
        CHECK(first.triangles ==
              static_cast<int>((FakeGl::draws[0].verts.size() + FakeGl::draws[1].verts.size()) /
                               (3 * kStride)));
        CHECK(FakeGl::uploads == typeUploads + 2);
        CHECK(FakeGl::made == typeBuffers + 2);

        FakeGl::keep = false;
        const std::size_t before = allocationCount();
        int calls = 0;
        for (int i = 0; i < 100; ++i) calls += frame().drawCalls;
        CHECK(allocationCount() == before);
        CHECK(calls == 200);
        CHECK(FakeGl::uploads == typeUploads + 2);

        groups[0] = groupOf({standing(0, 0, 0, 0)}, 2);
        CHECK(frame().drawCalls == 2);
        CHECK(FakeGl::uploads == typeUploads + 3);
        CHECK(FakeGl::made == typeBuffers + 2);
        renderer.setTypes(kKinds, kSpansM);  // other types: built again
        frame();
        CHECK(FakeGl::uploads == typeUploads + 5);
    }
    CHECK(FakeGl::deleted == FakeGl::made);
}

TEST_CASE("traffic parked mesh: left out behind, beside, far away and in poor visibility") {
    const gfx::GlApi api = fakeGl();
    TrafficRenderer renderer(api, gfx::GlFlavor::Es2);
    REQUIRE(renderer.init());
    renderer.setTypes(kKinds, kSpansM);
    const int typeUploads = FakeGl::uploads;
    const ParkedGroup g = groupOf({standing(0, 0, 0, 1)});  // radius 100 m
    Atmosphere atmosphere;
    atmosphere.setVisibilityM(40000);
    auto draws = [&](const gfx::Camera& camera, int viewportH = 480) {
        renderer.clearFrame();
        renderer.renderParked(camera, viewportH, &g, 1, atmosphere);
        return renderer.stats().drawCalls;
    };
    CHECK(draws(cameraAt(0, 500, 180)) == 0);  // behind
    CHECK(draws(cameraAt(0, 500, 90)) == 0);   // beside
    // 36 m are 2 px at 8.3 km on 480 lines, at twice that on 960.
    CHECK(draws(cameraAt(0, 8600)) == 0);
    CHECK(FakeGl::uploads == typeUploads);  // nothing built for what is not seen
    CHECK(draws(cameraAt(0, 8300)) == 1);
    CHECK(draws(cameraAt(0, 8600), 960) == 1);
    CHECK(draws(cameraAt(0, -50)) == 1);  // the eye among them, past the middle
    atmosphere.setVisibilityM(3000);
    CHECK(draws(cameraAt(0, 5000)) == 0);
    CHECK(draws(cameraAt(0, 2000)) == 1);
}

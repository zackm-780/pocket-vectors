// Hud::draw against a fake GL: one batched draw call, declutter levels change the amount of
// geometry, warnings and messages add geometry, an invalid state draws nothing and the H3 overlay
// hook is called. No GL context needed.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstring>
#include <vector>

#include "core/MessageQueue.h"
#include "core/Units.h"
#include "gfx/Camera.h"
#include "hud/Hud.h"
#include "hud/NavHud.h"
#include "hud/NavHudFake.h"

using namespace fsim;
using namespace fsim::gfx;

namespace {

struct HudFakeGl {
    static inline int drawArrays = 0;
    GlApi api;
    HudFakeGl() {
        drawArrays = 0;
        api.Viewport = [](GLint, GLint, GLsizei, GLsizei) {};
        api.Enable = [](GLenum) {};
        api.Disable = [](GLenum) {};
        api.BlendFunc = [](GLenum, GLenum) {};
        api.GenBuffers = [](GLsizei n, GLuint* b) {
            for (GLsizei i = 0; i < n; ++i) b[i] = 7;
        };
        api.DeleteBuffers = [](GLsizei, const GLuint*) {};
        api.BindBuffer = [](GLenum, GLuint) {};
        api.BufferData = [](GLenum, GLsizeiptr, const void*, GLenum) {};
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
        api.GetUniformLocation = [](GLuint, const GLchar*) -> GLint { return 0; };
        api.Uniform4f = [](GLint, GLfloat, GLfloat, GLfloat, GLfloat) {};
        api.EnableVertexAttribArray = [](GLuint) {};
        api.DisableVertexAttribArray = [](GLuint) {};
        api.VertexAttribPointer = [](GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {};
        api.DrawArrays = [](GLenum, GLint, GLsizei) { ++drawArrays; };
        api.DrawElements = [](GLenum, GLsizei, GLenum, const void*) {};
    }
};

struct Scene {
    HudFakeGl gl;
    Renderer2D r2d{gl.api, GlFlavor::Desktop21};
    Camera cam;
    AircraftState s;
    ControlInputs c;
    AircraftProfile p;
    MessageQueue msgs;
    HudOptions opt;
    Hud hud;

    Scene() {
        r2d.init();
        s.valid = true;
        s.latDeg = 40;
        s.lonDeg = -100;
        s.altMslFt = 3000;
        s.altAglFt = 1000;
        s.pitchRad = 0.05f;
        s.headingTrueRad = 1.5f;
        s.iasKt = 110;
        s.velEastMps = 55;
        s.engineCount = 1;
        s.engines[0].running = true;
        s.engines[0].rpm = 2300;
        s.gearPosNorm = 1;
        p.engineCount = 1;
        const char* labels[] = {"UP", "10", "20", "30"};
        for (int i = 0; i < 4; ++i) {
            FlapDetent d;
            d.cmdNorm = i / 3.0f;
            std::strncpy(d.label, labels[i], sizeof d.label - 1);
            p.flapDetents.push_back(d);
        }
        p.vs0Kt = 40;
        p.vs1Kt = 48;
        p.vfeKt = 85;
        p.vneKt = 163;
        cam.setLens(55.0f);
        cam.setViewport(640, 480);
        cam.setPoseFromAircraft(s);
    }

    int vertices() {
        r2d.begin(640, 480);
        hud.draw(r2d, cam, s, c, p, msgs, opt);
        const int n = r2d.pendingVertexCount();
        r2d.end();
        return n;
    }
};

struct CountingOverlay : HudOverlay {
    int calls = 0;
    float headingMagDeg = -1;
    void draw(const HudFrame& f) override {
        ++calls;
        headingMagDeg = f.headingMagDeg;
    }
};

// A3: a blue box over the warning and message lines. A front fill, so that the order of the calls
// decides what is on top (a back fill is under every stroke anyway).
struct BoxInset : HudOverlay {
    static constexpr float kX = 160, kY = 270, kW = 320, kH = 75;
    int calls = 0;
    void draw(const HudFrame& f) override {
        ++calls;
        f.r.fillRect(kX, kY, kW, kH, Color(0, 0, 1), FillMode::Front);
    }
};

std::vector<Renderer2D::Vertex> batchOf(Scene& sc, HudOverlay* inset) {
    sc.r2d.begin(640, 480);
    sc.hud.draw(sc.r2d, sc.cam, sc.s, sc.c, sc.p, sc.msgs, sc.opt, inset);
    sc.r2d.end();
    const Renderer2D::Vertex* v = sc.r2d.batchData();
    return {v, v + sc.r2d.batchVertexCount()};
}

// The box around some vertices.
struct Extent {
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    void add(const Renderer2D::Vertex& v) {
        x0 = std::min(x0, v.x);
        y0 = std::min(y0, v.y);
        x1 = std::max(x1, v.x);
        y1 = std::max(y1, v.y);
    }
};

}  // namespace

TEST_CASE("hud: a frame is one batched draw call") {
    Scene sc;
    sc.r2d.begin(640, 480);
    sc.hud.draw(sc.r2d, sc.cam, sc.s, sc.c, sc.p, sc.msgs, sc.opt);
    sc.r2d.end();
    CHECK(sc.r2d.stats().drawCalls == 1);
    CHECK(sc.r2d.stats().triangles > 500);  // a real HUD, not an empty batch
    // The 4k line-quad budget of the perf table (PLAN) is about 8k triangles.
    CHECK(sc.r2d.stats().triangles < 8000);
}

TEST_CASE("hud: invalid aircraft state draws nothing") {
    Scene sc;
    sc.s.valid = false;
    CHECK(sc.vertices() == 0);
}

TEST_CASE("hud: declutter levels reduce the geometry FULL > STD > MIN") {
    Scene sc;
    sc.opt.declutter = Declutter::Full;
    const int full = sc.vertices();
    sc.opt.declutter = Declutter::Std;
    const int std_ = sc.vertices();
    sc.opt.declutter = Declutter::Min;
    const int min = sc.vertices();
    CHECK(full > std_);
    CHECK(std_ > min);
    CHECK(min > 0);  // attitude, tapes and FPV stay
}

TEST_CASE("hud: warnings and fresh messages add geometry, old messages do not") {
    Scene sc;
    const int base = sc.vertices();

    sc.s.stallWarning = true;
    sc.msgs.tick(1.0);
    const int stall = sc.vertices();  // flashing: first frame of the warning is visible
    CHECK(stall > base);
    sc.s.stallWarning = false;

    CHECK(sc.vertices() == base);
    sc.msgs.post("FLAPS 20");
    CHECK(sc.vertices() > base);
    sc.msgs.tick(2.1);  // older than the 2 s life
    CHECK(sc.vertices() == base);

    // Only the newest three show.
    sc.msgs.post("X");
    sc.msgs.post("X");
    sc.msgs.post("X");
    const int three = sc.vertices();
    sc.msgs.post("X");
    CHECK(sc.vertices() == three);  // the fourth message is not drawn
}

TEST_CASE("hud: paused flag shows PAUSED even when MIN declutter hides the status rows") {
    Scene sc;
    sc.opt.declutter = Declutter::Min;
    const int base = sc.vertices();
    sc.opt.paused = true;
    CHECK(sc.vertices() > base);
}

TEST_CASE("hud: H3 overlay is called once per frame with the magnetic heading") {
    Scene sc;
    CountingOverlay overlay;
    sc.hud.setOverlay(&overlay);
    sc.opt.magVarDeg = 10.0f;
    sc.vertices();
    CHECK(overlay.calls == 1);
    CHECK(overlay.headingMagDeg == doctest::Approx(radToDeg(1.5) - 10.0).epsilon(1e-3));
}

TEST_CASE("hud: wide screens and both HUD colors draw without fault") {
    Scene sc;
    sc.cam.setViewport(1280, 720);
    sc.cam.setPoseFromAircraft(sc.s);
    sc.opt.color = HudPalette::Amber;
    sc.r2d.begin(1280, 720);
    sc.hud.draw(sc.r2d, sc.cam, sc.s, sc.c, sc.p, sc.msgs, sc.opt);
    sc.r2d.end();
    CHECK(sc.r2d.stats().drawCalls == 1);
    // Every vertex stays on the canvas (plus a little for outlines) at 16:9.
    for (int i = 0; i < sc.r2d.batchVertexCount(); ++i) {
        const auto& v = sc.r2d.batchData()[i];
        CHECK(v.x > -40);
        CHECK(v.x < sc.r2d.virtualWidth() + 40);
    }
}

TEST_CASE("hud: the cockpit batch with the ILS overlay stays under 40k vertices") {
    // X3c: the device spent 8 ms on the HUD at 33.8k vertices (2026-11-05). The vertex count is
    // what the CPU, the upload and the GPU pay for; keep an eye on it.
    Scene sc;
    NavHud nav;
    sc.hud.setOverlay(&nav);
    NavState ns;
    AutopilotState ap;
    std::uint32_t warn = 0;
    REQUIRE(hudFake("loc_gs", 1, sc.s, 0, ns, ap, warn));
    nav.setStates(ns, ap);
    sc.opt.extraWarnings = warn;
    const int n = sc.vertices();
    CHECK(n > 20000);  // the full HUD: tapes, ladder, FMA, nav box, scales
    CHECK(n < 40000);
    CHECK(sc.r2d.stats().drawCalls == 1);
}

TEST_CASE("hud: an inset is drawn under the warnings and messages, and only in the cockpit") {
    Scene sc;
    sc.opt.extraWarnings = warningBit(WarningId::Traffic);
    sc.opt.trafficText = "TRAFFIC 12 O'CLOCK LEVEL 1.5 NM";
    sc.msgs.post("1X: TRAFFIC");
    BoxInset inset;
    const std::vector<Renderer2D::Vertex> without = batchOf(sc, nullptr);
    const std::vector<Renderer2D::Vertex> with = batchOf(sc, &inset);
    REQUIRE(inset.calls == 1);

    // In draw order: the box, then a dark plate, then the amber of the warning, then the white of
    // the message; and everything but the box and the plate is the picture without an inset.
    auto isAmber = [](const Renderer2D::Vertex& v) {
        return v.r == 255 && v.g > 150 && v.g < 220 && v.b < 60;
    };
    // Black at 0.9: the outlines are fainter and the panels are not this.
    auto isPlate = [](const Renderer2D::Vertex& v) {
        return v.r == 0 && v.g == 0 && v.b == 0 && v.a == 230;
    };
    CHECK(std::none_of(without.begin(), without.end(), isPlate));
    int boxVertices = 0, plateVertices = 0, under = 0, amberOver = 0, whiteOver = 0;
    Extent plate, amber;
    std::size_t next = 0;
    bool same = true;
    for (const Renderer2D::Vertex& v : with) {
        if (v.r == 0 && v.g == 0 && v.b == 255) {
            ++boxVertices;
            continue;
        }
        if (isPlate(v)) {
            CHECK(boxVertices > 0);
            CHECK(amberOver == 0);
            ++plateVertices;
            plate.add(v);
            continue;
        }
        same = same && next < without.size() && std::memcmp(&v, &without[next], sizeof v) == 0;
        ++next;
        const bool inBox = v.x > BoxInset::kX && v.x < BoxInset::kX + BoxInset::kW &&
                           v.y > BoxInset::kY && v.y < BoxInset::kY + BoxInset::kH;
        const bool white = v.r == 255 && v.g == 255 && v.b == 255;
        if (boxVertices > 0 && isAmber(v)) amber.add(v);
        if (!inBox || !(isAmber(v) || white)) continue;
        if (boxVertices == 0)
            ++under;
        else
            ++(white ? whiteOver : amberOver);
    }
    CHECK(boxVertices > 0);
    CHECK(under == 0);
    CHECK(amberOver > 100);
    CHECK(whiteOver > 50);
    CHECK(same);
    CHECK(next == without.size());
    REQUIRE(plateVertices == 6);  // one rectangle for the one line
    CHECK(plate.x0 < amber.x0);
    CHECK(plate.x1 > amber.x1);
    CHECK(plate.y0 < amber.y0);
    CHECK(plate.y1 > amber.y1);

    // Two lines, a plate each, and no plate over a line that is already there.
    sc.opt.extraWarnings |= warningBit(WarningId::ApOff);
    const std::vector<Renderer2D::Vertex> two = batchOf(sc, &inset);
    std::vector<Renderer2D::Vertex> text;
    Extent one;
    int plates = 0, corners = 0, covered = 0;
    for (const Renderer2D::Vertex& v : two) {
        if (isAmber(v)) text.push_back(v);
        if (!isPlate(v)) continue;
        one.add(v);
        if (++corners < 6) continue;
        ++plates;
        for (const Renderer2D::Vertex& a : text)
            covered += a.x > one.x0 && a.x < one.x1 && a.y > one.y0 && a.y < one.y1 ? 1 : 0;
        one = Extent{};
        corners = 0;
    }
    CHECK(plates == 2);
    CHECK(covered == 0);
    sc.opt.extraWarnings = warningBit(WarningId::Traffic);

    sc.opt.externalView = true;  // the chase view has no inset, and so no plate
    const std::vector<Renderer2D::Vertex> chase = batchOf(sc, &inset);
    CHECK(std::none_of(chase.begin(), chase.end(), isPlate));
    CHECK(inset.calls == 2);
}

#pragma once
// A2: the traffic in the 3D view (TRAFFIC.md section 4): one mesh per aircraft kind and gear
// state (built once, one draw per model) and one batch of point sprites for all the dots and
// lights. TrafficDrawList.h decides what is drawn. A6: each airport's parked aircraft are one more
// mesh and draw (ParkedMesh.h). No GL buffer is created or resized per frame: a parked mesh's is
// filled only when its group has changed.

#include <array>
#include <cstdint>
#include <vector>

#include "gfx/Camera.h"
#include "gfx/GlApi.h"
#include "gfx/Shader.h"
#include "world/Atmosphere.h"
#include "world/ExternalViewModel.h"
#include "world/ParkedMesh.h"
#include "world/TrafficDrawList.h"

namespace fsim::world {

struct TrafficRenderStats {
    int drawCalls = 0, triangles = 0, models = 0, dots = 0, sprites = 0;
};

class TrafficRenderer {
public:
    TrafficRenderer(const gfx::GlApi& gl, gfx::GlFlavor flavor) : gl_(gl), flavor_(flavor) {}
    ~TrafficRenderer();
    TrafficRenderer(const TrafficRenderer&) = delete;
    TrafficRenderer& operator=(const TrafficRenderer&) = delete;

    bool init();
    // The model kind and wingspan of each traffic type (by type index; no span: the template's).
    // Builds the meshes that are still missing: call at a flight's start, not per frame.
    void setTypes(const std::vector<ExternalModelKind>& kindByType,
                  const std::vector<float>& wingspanMByType = {});
    int typeCount() const { return static_cast<int>(kinds_.size()); }

    // Before the clouds: the models, and the sprites of the aircraft a cloud may cover. Nothing to
    // draw: no GL call.
    void render(const gfx::Camera& camera, int viewportW, int viewportH,
                const TrafficDrawInputs& inputs, int maxModels, const Atmosphere& atmosphere,
                const CloudDeck& clouds, double clockS);
    // A6: after render(), which starts the frame's stats. A group's mesh is built and uploaded
    // when its revision has changed: the only time anything is built or allocated here.
    void renderParked(const gfx::Camera& camera, int viewportH, const traffic::ParkedGroup* groups,
                      int groupCount, const Atmosphere& atmosphere);
    // After the clouds: the other sprites, without depth writes. A cloud behind them is already
    // drawn, so their half-transparent pixels show it and not the sky.
    void renderAfterClouds(const gfx::Camera& camera);
    const TrafficRenderStats& stats() const { return stats_; }
    void clearFrame() {  // a frame in which it isn't drawn
        stats_ = {};
        lateCount_ = 0;
    }

private:
    static constexpr int kKinds = 5;
    static constexpr int kSpriteVboRing = 4;
    struct Mesh {
        gfx::GLuint vbo = 0;
        int vertexCount = 0, triangles = 0;
        float spanM = 0;
    };

    struct ParkedBuffer {
        gfx::GLuint vbo = 0;
        int vertexCount = 0;
        std::uint32_t revision = 0;  // of the group it was built from
    };

    void buildMesh(ExternalModelKind kind, bool gearDown, std::vector<float>& verts);
    void upload(ParkedBuffer& buffer, const traffic::ParkedGroup& group);
    void startModels(const Atmosphere& atmosphere);  // the program and state, until endModels
    void drawMesh(gfx::GLuint vbo, int vertexCount);
    void endModels();
    void drawModels(const gfx::Camera& camera, const TrafficDrawInputs& inputs,
                    const Atmosphere& atmosphere);
    void drawSprites(const gfx::Camera& camera, int first, int count, bool writeDepth);

    const gfx::GlApi& gl_;
    gfx::GlFlavor flavor_;
    gfx::ShaderProgram modelProgram_, spriteProgram_;
    gfx::GLint uMvp_ = -1, uMv_ = -1, uSun_ = -1, uAmbient_ = -1, uDiffuse_ = -1, uTint_ = -1;
    gfx::GLint uSpriteMvp_ = -1;
    FogUniforms fog_;
    bool ready_ = false;

    std::vector<ExternalModelKind> kinds_;
    std::array<std::array<Mesh, 2>, kKinds> meshes_{};  // [kind][gear down]
    // A6: the gear down templates stay for merging the parked ones.
    std::array<std::vector<float>, kKinds> templates_;
    std::vector<ParkedModel> parkedModels_;  // by type index
    std::array<ParkedBuffer, traffic::kMaxParkedGroups> parked_{};

    std::array<gfx::GLuint, kSpriteVboRing> spriteVbos_{};
    int vboNext_ = 0;
    gfx::GLuint frameVbo_ = 0;           // this frame's sprites
    int lateFirst_ = 0, lateCount_ = 0;  // those still to be drawn after the clouds
    TrafficDrawMemory memory_;
    TrafficDrawList list_;
    std::array<TrafficSprite, kMaxTrafficSprites> sprites_{};
    TrafficRenderStats stats_;
};

}  // namespace fsim::world

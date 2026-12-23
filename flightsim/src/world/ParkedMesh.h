#pragma once
// A6: the standing aircraft of one airport as one mesh (TRAFFIC.md section 4), without GL:
// TrafficRenderer.h uploads and draws it. Also the template every traffic model is drawn from.

#include <vector>

#include "core/Geo.h"
#include "traffic/ParkedAircraft.h"
#include "world/ExternalViewModel.h"

namespace fsim::world {

// Three plain paint schemes: white, cream, pale blue.
constexpr float kTrafficTints[3][3] = {
    {1.0f, 1.0f, 1.0f}, {1.0f, 0.92f, 0.78f}, {0.78f, 0.87f, 1.0f}};

// One kind as traffic is drawn: the template's own span and, with the gear down, the wheels at the
// origin, so that a pose's height is where they stand.
ExternalModelInfo buildTrafficTemplate(ExternalModelKind kind, bool gearDown,
                                       std::vector<float>& out);

struct ParkedModel {                           // one traffic type when it stands
    const std::vector<float>* mesh = nullptr;  // its kind's template, gear down
    float meshSpanM = 0, wingspanM = 0;        // of the template and of the type
};

// Where the merged mesh is: the middle of its group, x east, y north, z up.
struct ParkedFrame {
    Ecef anchor;
    Mat3d enuToEcef;
};
ParkedFrame parkedFrame(const traffic::ParkedGroup& group);

// Every aircraft of the group in parkedFrame, tinted, kExternalVertexFloats per vertex as in the
// templates. models: by type index. `out` is cleared first. At most kMaxParkedTriangles: an
// aircraft that would go over is left out whole.
void buildParkedMesh(const traffic::ParkedGroup& group, const ParkedModel* models, int modelCount,
                     std::vector<float>& out);

}  // namespace fsim::world

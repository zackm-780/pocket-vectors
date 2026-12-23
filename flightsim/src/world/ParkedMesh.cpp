#include "world/ParkedMesh.h"

#include <cstddef>

#include "core/Units.h"

namespace fsim::world {
namespace {

// buildExternalModel takes 0 for "the template's own CG height": this is the ground itself.
constexpr float kWheelsAtOriginM = 0.001f;
constexpr size_t kFloatsPerTriangle = 3 * kExternalVertexFloats;

Ecef ecefOf(double latDeg, double lonDeg, double altMslFt) {
    GeoPos geo;
    geo.latDeg = latDeg;
    geo.lonDeg = lonDeg;
    geo.altMslM = ftToM(altMslFt);
    return geodeticToEcef(geo);
}

}  // namespace

ExternalModelInfo buildTrafficTemplate(ExternalModelKind kind, bool gearDown,
                                       std::vector<float>& out) {
    ExternalModelParams p;
    p.kind = kind;
    p.engineCount = kind == ExternalModelKind::Single ? 1 : 2;  // one mesh per kind
    p.gearNorm = gearDown ? 1.0f : 0.0f;
    if (gearDown) p.gearHeightM = kWheelsAtOriginM;
    return buildExternalModel(p, out);
}

ParkedFrame parkedFrame(const traffic::ParkedGroup& group) {
    const Mat3d ned = nedToEcef(group.latDeg, group.lonDeg);
    ParkedFrame f;
    f.anchor = ecefOf(group.latDeg, group.lonDeg, group.altMslFt);
    for (int r = 0; r < 3; ++r) {
        f.enuToEcef.m[r][0] = ned.m[r][1];
        f.enuToEcef.m[r][1] = ned.m[r][0];
        f.enuToEcef.m[r][2] = -ned.m[r][2];
    }
    return f;
}

void buildParkedMesh(const traffic::ParkedGroup& group, const ParkedModel* models, int modelCount,
                     std::vector<float>& out) {
    out.clear();
    out.reserve(traffic::kMaxParkedTriangles * kFloatsPerTriangle);
    const ParkedFrame frame = parkedFrame(group);
    const Mat3d ecefToEnu = transpose(frame.enuToEcef);
    for (int i = 0; i < group.count; ++i) {
        const traffic::ParkedAircraft& a = group.aircraft[static_cast<size_t>(i)];
        if (a.typeIndex < 0 || a.typeIndex >= modelCount) continue;
        const ParkedModel& model = models[a.typeIndex];
        if (!model.mesh || model.meshSpanM <= 0) continue;
        const std::vector<float>& mesh = *model.mesh;
        if (out.size() + mesh.size() > traffic::kMaxParkedTriangles * kFloatsPerTriangle) continue;

        // In ECEF and from there: the earth curves away under the anchor's east and north.
        const Ecef at = ecefOf(a.pose.latDeg, a.pose.lonDeg, a.pose.altMslFt);
        const Vec3d offset =
            ecefToEnu * Vec3d{at.x - frame.anchor.x, at.y - frame.anchor.y, at.z - frame.anchor.z};
        const Mat3d bodyToEnu =
            ecefToEnu * (nedToEcef(a.pose.latDeg, a.pose.lonDeg) *
                         bodyToNed(a.pose.rollRad, a.pose.pitchRad, a.pose.headingTrueRad));
        const double scale = model.wingspanM / model.meshSpanM;
        const float* tint = kTrafficTints[(i + a.typeIndex) % 3];
        for (size_t v = 0; v + kExternalVertexFloats <= mesh.size(); v += kExternalVertexFloats) {
            const Vec3d p =
                bodyToEnu * Vec3d{mesh[v] * scale, mesh[v + 1] * scale, mesh[v + 2] * scale};
            const Vec3d n = bodyToEnu * Vec3d{mesh[v + 3], mesh[v + 4], mesh[v + 5]};
            out.insert(out.end(),
                       {static_cast<float>(offset.x + p.x), static_cast<float>(offset.y + p.y),
                        static_cast<float>(offset.z + p.z), static_cast<float>(n.x),
                        static_cast<float>(n.y), static_cast<float>(n.z), mesh[v + 6] * tint[0],
                        mesh[v + 7] * tint[1], mesh[v + 8] * tint[2]});
        }
    }
}

}  // namespace fsim::world

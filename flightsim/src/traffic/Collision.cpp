#include "traffic/Collision.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "core/Units.h"
#include "traffic/TrafficSystem.h"
#include "world/ExternalViewModel.h"

namespace fsim::traffic {
namespace {

constexpr double kFuselageRadiusShare =
    0.05;                                   // of the length: the half width of the models' bodies
constexpr double kWingRadiusShare = 0.015;  // of the span, not scaled
constexpr double kSweepStepM = 0.5;         // of relative movement
constexpr int kMaxSweepSteps = 256;
constexpr int kCapsules = 2;  // fuselage, wing
constexpr int kEnds = 2 * kCapsules;
// Farther off than this an aircraft cannot be touched in this tick: the two largest shapes reach
// 65 m together and both move under 100 m in a tick at any speed of the game.
constexpr double kOutOfReachM = 1000;

using Ends = std::array<Vec3d, kEnds>;  // fuselage tail, nose; wing left, right

Vec3d add(const Vec3d& a, const Vec3d& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Vec3d sub(const Vec3d& a, const Vec3d& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
Vec3d scaled(const Vec3d& a, double k) {
    return {a.x * k, a.y * k, a.z * k};
}
Vec3d lerp(const Vec3d& a, const Vec3d& b, double t) {
    return add(a, scaled(sub(b, a), t));
}
double dot(const Vec3d& a, const Vec3d& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
double length(const Vec3d& a) {
    return std::sqrt(dot(a, a));
}

// The closest points of two segments (Ericson, Real-Time Collision Detection 5.1.9): the square of
// their distance. Either may be a point; parallel ones are fine.
double segmentDistSqM2(const Vec3d& p1, const Vec3d& q1, const Vec3d& p2, const Vec3d& q2) {
    constexpr double kTiny = 1e-12;
    const Vec3d d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    double s = 0, t = 0;
    if (a <= kTiny) {
        if (e > kTiny) t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = dot(d1, r);
        if (e <= kTiny) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = dot(d1, d2);
            const double denom = a * e - b * b;  // 0 when parallel: any s will do
            if (denom > kTiny * a * e) s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
            t = (b * s + f) / e;
            if (t < 0) {
                t = 0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1) {
                t = 1;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    const Vec3d gap = sub(add(p1, scaled(d1, s)), add(p2, scaled(d2, t)));
    return dot(gap, gap);
}

double fuselageRadiusM(const AircraftShape& s) {
    return kShapeScale * kFuselageRadiusShare * s.lengthM;
}
double wingRadiusM(const AircraftShape& s) {
    return kWingRadiusShare * s.spanM;
}

// The farthest a capsule reaches from the reference point, however the aircraft is turned.
double reachM(const AircraftShape& s) {
    return std::max(std::fabs(double(s.midXM)) + 0.5 * kShapeScale * s.lengthM,
                    0.5 * kShapeScale * s.spanM);
}

// The capsules' ends from the reference point, turned as the pose says.
Ends endsOf(const TrafficPose& p, const AircraftShape& s) {
    const double sh = std::sin(p.headingTrueRad), ch = std::cos(p.headingTrueRad);
    const double sp = std::sin(p.pitchRad), cp = std::cos(p.pitchRad);
    const double sr = std::sin(p.rollRad), cr = std::cos(p.rollRad);
    const Vec3d nose{sh * cp, ch * cp, sp};
    const Vec3d right{cr * ch + sr * sh * sp, -cr * sh + sr * ch * sp, -sr * cp};
    const double halfBodyM = 0.5 * kShapeScale * s.lengthM - fuselageRadiusM(s);
    const double halfWingM = 0.5 * kShapeScale * s.spanM - wingRadiusM(s);
    return {scaled(nose, s.midXM - halfBodyM), scaled(nose, s.midXM + halfBodyM),
            scaled(right, -halfWingM), scaled(right, halfWingM)};
}

double largestMoveM(const Ends& from, const Ends& to) {
    double m = 0;
    for (int i = 0; i < kEnds; ++i)
        m = std::max(m, length(sub(to[static_cast<size_t>(i)], from[static_cast<size_t>(i)])));
    return m;
}

}  // namespace

AircraftShape aircraftShape(const AircraftProfile& profile) {
    world::ExternalModelParams params;
    params.kind = world::externalModelFor(profile);
    params.engineCount = profile.engineCount;
    params.spanM = profile.wingspanM;
    std::vector<float> mesh;
    const world::ExternalModelInfo info = world::buildExternalModel(params, mesh);
    AircraftShape s;
    s.lengthM = info.lengthM;
    s.spanM = info.spanM;
    s.midXM = 0.5f * (info.minXM + info.maxXM);
    s.triangles = info.triangles;
    return s;
}

bool capsulesTouch(const Capsule& a, const Capsule& b) {
    const double reach = a.radiusM + b.radiusM;
    return segmentDistSqM2(a.aM, a.bM, b.aM, b.bM) <= reach * reach;
}

std::array<Capsule, 2> aircraftCapsules(const TrafficPose& pose, const AircraftShape& shape) {
    const Ends e = endsOf(pose, shape);
    return {Capsule{e[0], e[1], fuselageRadiusM(shape)}, Capsule{e[2], e[3], wingRadiusM(shape)}};
}

bool sweptHit(const TrafficPose& prevA, const TrafficPose& curA, const TrafficPose& prevB,
              const TrafficPose& curB, const AircraftShape& shapeA, const AircraftShape& shapeB,
              double* atShare) {
    // East / north / up metres from A's reference point, which the frame moves with.
    const double mPerDeg = kEarthRadiusM * kRadPerDeg;
    const double mPerDegEast = mPerDeg * std::cos(degToRad(curA.latDeg));
    const bool onGround = curA.onGround && curB.onGround;
    auto offset = [&](const TrafficPose& a, const TrafficPose& b) {
        return Vec3d{wrap180(b.lonDeg - a.lonDeg) * mPerDegEast, (b.latDeg - a.latDeg) * mPerDeg,
                     onGround ? 0.0 : ftToM(b.altMslFt - a.altMslFt)};
    };
    const Vec3d fromM = offset(prevA, prevB), toM = offset(curA, curB);

    // Spheres first: rejects almost every pair.
    const Vec3d way = sub(toM, fromM);
    const double waySq = dot(way, way);
    const double closest = waySq > 0 ? std::clamp(-dot(fromM, way) / waySq, 0.0, 1.0) : 0.0;
    const Vec3d nearest = add(fromM, scaled(way, closest));
    const double reach = reachM(shapeA) + reachM(shapeB);
    if (dot(nearest, nearest) > reach * reach) return false;

    const Ends a0 = endsOf(prevA, shapeA), a1 = endsOf(curA, shapeA);
    Ends b0 = endsOf(prevB, shapeB), b1 = endsOf(curB, shapeB);
    for (size_t i = 0; i < kEnds; ++i) {
        b0[i] = add(b0[i], fromM);
        b1[i] = add(b1[i], toM);
    }
    const double movedM = largestMoveM(a0, a1) + largestMoveM(b0, b1);
    const int steps =
        static_cast<int>(std::clamp(std::ceil(movedM / kSweepStepM), 1.0, double(kMaxSweepSteps)));
    const std::array<double, kCapsules> radiusA{fuselageRadiusM(shapeA), wingRadiusM(shapeA)};
    const std::array<double, kCapsules> radiusB{fuselageRadiusM(shapeB), wingRadiusM(shapeB)};
    for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / steps;
        for (size_t i = 0; i < kCapsules; ++i) {
            const Capsule a{lerp(a0[2 * i], a1[2 * i], t), lerp(a0[2 * i + 1], a1[2 * i + 1], t),
                            radiusA[i]};
            for (size_t j = 0; j < kCapsules; ++j) {
                const Capsule b{lerp(b0[2 * j], b1[2 * j], t),
                                lerp(b0[2 * j + 1], b1[2 * j + 1], t), radiusB[j]};
                if (!capsulesTouch(a, b)) continue;
                if (atShare) *atShare = t;
                return true;
            }
        }
    }
    return false;
}

const char* hitReason(HitKind k) {
    switch (k) {
    case HitKind::None: break;
    case HitKind::Midair: return "midair collision";
    case HitKind::OnGround: return "hit traffic on the ground";
    case HitKind::Parked: return "hit a parked aircraft";
    }
    return "";
}

TrafficPose poseOf(const PlayerView& p) {
    TrafficPose pose;
    pose.latDeg = p.latDeg;
    pose.lonDeg = p.lonDeg;
    pose.altMslFt = p.altMslFt;
    pose.headingTrueRad = p.headingTrueRad;
    pose.pitchRad = p.pitchRad;
    pose.rollRad = p.rollRad;
    pose.trackTrueRad = p.trackTrueRad;
    pose.gsKt = p.gsKt;
    pose.vsFpm = p.vsFpm;
    pose.onGround = p.onGround;
    return pose;
}

Hit playerHit(const TrafficSystem& traffic, const AircraftShape& playerShape,
              const PlayerView& prev, const PlayerView& cur, double fromAlpha, double toAlpha) {
    const TrafficPose from = poseOf(prev), to = poseOf(cur);
    const double mPerDeg = kEarthRadiusM * kRadPerDeg;
    const double mPerDegEast = mPerDeg * std::cos(degToRad(cur.latDeg));
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = traffic.aircraft()[static_cast<size_t>(i)];
        if (!a.active()) continue;
        // Most aircraft are miles away. With the player on the ground the height may not count.
        const double northM = (a.cur.latDeg - cur.latDeg) * mPerDeg;
        if (std::fabs(northM) > kOutOfReachM) continue;
        if (!cur.onGround && std::fabs(ftToM(a.cur.altMslFt - cur.altMslFt)) > kOutOfReachM)
            continue;
        const double eastM = wrap180(a.cur.lonDeg - cur.lonDeg) * mPerDegEast;
        if (northM * northM + eastM * eastM > kOutOfReachM * kOutOfReachM) continue;
        double share = 0;
        if (!sweptHit(from, to, traffic.pose(i, fromAlpha), traffic.pose(i, toAlpha), playerShape,
                      traffic.type(a.typeIndex).shape, &share))
            continue;
        share = fromAlpha + (toAlpha - fromAlpha) * share;
        if (a.state == TrafficState::Parked) return {HitKind::Parked, i, share};
        // A landing aircraft that runs into the player on the runway is no midair either.
        const bool onGround = a.cur.onGround || cur.onGround;
        return {onGround ? HitKind::OnGround : HitKind::Midair, i, share};
    }
    for (int g = 0; g < kMaxParkedGroups; ++g) {
        const ParkedGroup& group = traffic.parked(g);
        if (group.count == 0) continue;
        const double outM = group.radiusM + kOutOfReachM;
        const double northM = (group.latDeg - cur.latDeg) * mPerDeg;
        const double eastM = wrap180(group.lonDeg - cur.lonDeg) * mPerDegEast;
        if (northM * northM + eastM * eastM > outM * outM) continue;
        if (!cur.onGround && std::fabs(ftToM(group.altMslFt - cur.altMslFt)) > kOutOfReachM)
            continue;
        for (int i = 0; i < group.count; ++i) {
            const ParkedAircraft& a = group.aircraft[static_cast<size_t>(i)];
            double share = 0;
            if (sweptHit(from, to, a.pose, a.pose, playerShape, traffic.type(a.typeIndex).shape,
                         &share))
                return {HitKind::Parked, -1, fromAlpha + (toAlpha - fromAlpha) * share, g, i};
        }
    }
    return {};
}

}  // namespace fsim::traffic

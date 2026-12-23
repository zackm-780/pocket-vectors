#pragma once
// A1: the path a traffic aircraft follows (TRAFFIC.md section 6): straight legs between points with
// a height and a speed, joined by fly-by arcs, in a local flat frame (east / north metres). At most
// 32 points and 60 NM. Pure geometry; sample() is a function of the distance along the path only.
//
// Between two points:
//  - a climb starts at the first point and a descent ends at the second, both at the type's rate
//    (HeightRule::TypeRate); or the height follows the straight line between them (Straight: a
//    glide path). The height of a point is reached abeam it, in the middle of its arc.
//  - the speed changes on the straight part only, at up to 1.5 kt/s: speeding up starts after the
//    first point's arc, slowing down ends before the second's.
// Bank and pitch come from the curvature and the slope around the aircraft, averaged over a few
// seconds, so they build up and fade instead of jumping.

#include <array>
#include <cstdint>

#include "core/Geo.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr int kMaxPathPoints = 32;
constexpr double kMaxPathNm = 60.0;
constexpr double kMaxPathBankDeg = 25.0;
constexpr double kMaxSpeedChangeKtps = 1.5;

enum class HeightRule : std::uint8_t { TypeRate, Straight };

struct TrafficPathPoint {
    double latDeg = 0, lonDeg = 0, altMslFt = 0;
    float iasKt = 0;
    HeightRule heightRule = HeightRule::TypeRate;  // how the height is reached from the last point
};

class TrafficPath {
public:
    // False (and an empty path) when the path cannot be flown: fewer than 2 or more than 32 points,
    // longer than 60 NM, a point above 85 degrees latitude, a leg of no length, a corner of more
    // than kMaxFlyByDeg (nav/FlyBy.h), one whose arc (22 degree design bank) does not fit into
    // half of each leg or would need more than 25 degrees, a speed outside the type's limits, a
    // wind the type cannot hold the track in, or a height or speed change that does not fit into
    // its leg. No allocation.
    bool build(const TrafficPathPoint* points, int count, const TrafficType& type,
               const TrafficWind& wind);
    void clear();

    bool empty() const { return pointCount_ == 0; }
    int pointCount() const { return pointCount_; }
    double lengthM() const { return lengthM_; }
    // Distance along the path abeam point i (the middle of its arc).
    double pointDistM(int i) const { return abeamM_[i]; }

    // The pose at a distance along the path, clamped to its ends. gearDown and onGround are left
    // false: the path does not know them.
    TrafficPose sample(double distM) const;
    double iasKtAt(double distM) const;

private:
    // A straight or an arc, in path order.
    struct Segment {
        double startM = 0;
        double eastM = 0, northM = 0;      // straight: its start; arc: the centre
        double dirEast = 0, dirNorth = 0;  // straight: unit vector along it
        double radiusM = 0;                // arc: + = right turn; 0 = straight
        double courseRad = 0;              // at startM, from north, clockwise, not wrapped
        double bankCourseRad = 0;          // the same without the kinks that have no arc
        double curvaturePerM = 0;          // 1 / radiusM
    };
    // From abeam one point to abeam the next.
    struct Leg {
        double climbStartM = 0, climbEndM = 0;  // the height changes between these
        double rampStartM = 0, rampEndM = 0;    // the speed changes between these
        double altAFt = 0, altBFt = 0;
        double iasAKt = 0, iasBKt = 0;
    };

    bool layOut(const TrafficPathPoint* points, int count);
    bool fitProfile(const TrafficPathPoint* points, int count, const TrafficType& type);
    const Segment& segmentAt(double distM) const;
    int legAt(double distM) const;
    double altFtAt(double distM) const;

    std::array<Segment, 2 * kMaxPathPoints - 3> segments_{};
    std::array<Leg, kMaxPathPoints - 1> legs_{};
    std::array<double, kMaxPathPoints> abeamM_{};
    int segmentCount_ = 0;
    int pointCount_ = 0;
    double lengthM_ = 0;
    double lat0Deg_ = 0, lon0Deg_ = 0, invCosLat0_ = 1;
    double windEastKt_ = 0, windNorthKt_ = 0;
    double climbFpm_ = 0, descentFpm_ = 0;
    double vrefKt_ = 0, cruiseKt_ = 0;
};

}  // namespace fsim::traffic

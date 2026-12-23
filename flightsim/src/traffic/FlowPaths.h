#pragma once
// A5: how airport traffic moves (TRAFFIC.md sections 6 and 7): the air paths around one runway end,
// the motions on and just over it, and the future positions that keep two aircraft apart. Pure: no
// state shared between aircraft, no allocation. One wind for all of an aircraft's motions, or its
// nose jumps where they meet.

#include <array>
#include <cstdint>

#include "core/TerrainQuery.h"
#include "traffic/PlayerIntent.h"
#include "traffic/TrafficPath.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr double kPlanSepNm = 0.65, kPlanSepFt = 650;  // a plan keeps this; promised: 0.5 and 500

struct FlowSite {  // what every motion of an aircraft at a runway end is worked out from
    const FieldRunways* runways = nullptr;
    int runway = 0;
    const TrafficType* type = nullptr;
    const TerrainQuery* terrain = nullptr;
    TrafficWind wind;
};

// ---- air paths ----------------------------------------------------------------------------------

struct AirPath {
    TrafficPath path;
    double thrM = 0;               // abeam the threshold (paths that end at a flare)
    double baseM = 0, finalM = 0;  // where the base turn and the final begin
    double cruiseAltFt = 0;        // departurePath: the level it climbs to
};

// All are false when the path can't be flown or comes within 500 ft of the terrain away from the
// runway: try the next variant. side: -1 left, +1 right. The first five end at a flare.
// Straight in from lenNm, or joining from a side at 45 degrees.
bool finalPath(const FlowSite& site, double lenNm, int side, AirPath& out);
// From a liftoff liftM along the runway once round; finalNm and upwindExtraNm stretch it (0: as
// short as the type can fly it).
bool patternPath(const FlowSite& site, double liftM, double finalNm, double upwindExtraNm,
                 AirPath& out);
// 45 degrees onto the downwind at midfield, from lenNm outside it.
bool entryPath(const FlowSite& site, double lenNm, AirPath& out);
// From a place on the downwind to a final of finalNm or more.
bool extendPath(const FlowSite& site, const TrafficPose& from, double finalNm, AirPath& out);
// From a place on the final: ahead to 500 ft, 0.3 NM to the side and round again.
bool goAroundPath(const FlowSite& site, const TrafficPose& from, int side, AirPath& out);
// From anywhere in the air: climb, turn 90 degrees to the side and leave. side 0: straight ahead,
// without the terrain check, for when nothing else can be flown.
bool breakOffPath(const FlowSite& site, const TrafficPose& from, int side, AirPath& out);
// From a liftoff: ahead to 1,000 ft, turn by turnDeg and climb on to the cruising level.
bool departurePath(const FlowSite& site, double liftM, double turnDeg, double magVarDeg,
                   AirPath& out);

// Speed along a path. limitKt is a limit on the IAS (0: none; keeping it at or above the type's
// minKt is the caller's job): where the path is faster, the aircraft makes the limit's ground speed
// there. The ground speed never changes by more than kMaxSpeedChangeKtps, limit or not.

// One tick of kTrafficTickS along a path from `last`: the pose to drive.
TrafficPose flyPath(const FlowSite& site, const TrafficPath& path, double& distM,
                    const TrafficPose& last, double limitKt = 0);
// Seconds from distM to toM along the path, stepped as FlightTrack::followPath steps. gsKt: the
// ground speed now (0: the path's own there). Costs one path sample for each 5 s of the answer,
// 10 to 25 us on the desktop for a whole 14 NM arrival: ask when a path or a limit is set and about
// once a second per arrival, not every tick for all.
double secondsToGo(const TrafficPath& path, double distM, double toM, double limitKt = 0,
                   double gsKt = 0);

// ---- on the runway ------------------------------------------------------------------------------

// A motion on or just over a runway: lines and circles in the runway's frame, flown to a speed
// profile, so that everything is a function of the time since it began. Made by the functions
// below.
struct SurfaceMove {
    struct Piece {
        double xM, yM, angleRad, lenM;  // where it begins; the angle is off the landing direction
        int turn;                       // 0 straight, +1 right, -1 left
    };
    struct Phase {
        double tS, sM, vMps, aMps2;
    };
    struct At {
        double xM, yM, angleRad, sM, vMps;
    };

    std::array<Piece, 3> pieces{};
    std::array<Phase, 9> phases{};
    int pieceCount = 0, phaseCount = 0;
    double radiusM = 0, durationS = 0, lengthM = 0;
    double endM = 0, endMps = 0;          // of the phases so far
    double flareM = 0, flareHeightM = 0;  // a landing: airborne for this long
    double touchdownS = 0, brakeS = 0;    // a landing; a touch and go takes off at brakeS
    double rotateS = -1;                  // a takeoff: the nose comes up from here
    double crabRad = 0, pitchRad = 0;     // a landing's on arrival; a takeoff's drift at liftoff

    At at(double tS) const;
    double alongM(double tS) const { return at(tS).xM; }  // from the threshold
    TrafficPose pose(const FlowSite& site, double tS) const;

    At along(double sM) const;  // the place sM along the pieces
    void piece(double len, double angleRad, int turn);
    void phase(double durS, double aMps2);  // at endMps and endM, which it moves on
};

// The side of the runway the aprons are on: -1 left, +1 right.
int apronSide(const FieldRunways& runways, int runway);
double stopOffsetM(const FieldRunways& runways, int runway);  // of a stop beside the centerline

// From the end of a path that ends at a flare: flare, touchdown, braking to taxi speed. False when
// the touchdown isn't in the first third or the runway is too short.
bool landingMove(const FlowSite& site, const TrafficPose& atFlare, SurfaceMove& out);
// From fromM along the runway at speedMps to the liftoff. False when it isn't airborne by 80 %.
bool takeoffMove(const FlowSite& site, double fromM, double speedMps, SurfaceMove& out);
// A takeoff given up: brake to taxi speed.
SurfaceMove brakeMove(const FlowSite& site, double fromM, double speedMps);
// After a landing: rollOnM further, a right angle to the side and a stop clear of the runway.
SurfaceMove vacateMove(const FlowSite& site, double fromM, double rollOnM, int side);
// From the hold short point at fromM, which faces the runway, onto the centerline, rolling.
SurfaceMove lineUpMove(const FlowSite& site, double fromM, int side);
// From a stop after vacateMove at fromM, which faces away, back beside the runway to a stop at the
// hold short point at holdM, facing the runway. fromM - holdM is at least two turn radii.
SurfaceMove taxiBackMove(const FlowSite& site, double fromM, int side, double holdM);

// Where to leave the runway after a roll that ends fromM along it.
struct Spot {
    LatLon at;
    double clearM = 0;  // the player: 100 m; a stopped aircraft: 60 m
};
struct ExitPlan {
    int side = 1;
    double rollOnM = 0;
    bool free = true;  // false: nowhere is, and this is the apron side at the end of the roll
};
// preferSide: that side, however far on; else the other. 0: the apron side first at each place.
ExitPlan chooseExit(const FlowSite& site, double fromM, const Spot* spots, int count,
                    int preferSide = 0);

// ---- future positions ---------------------------------------------------------------------------

struct FlightTrack {  // where an aircraft will be, every kStepS of absolute sim time
    static constexpr int kFixes = 216;  // 18 minutes: a slowed light single on a long final
    static constexpr double kStepS = 5;
    struct Fix {
        float latDeg, lonDeg, altFt;
        bool airborne;
    };
    std::array<Fix, kFixes> fixes;  // the first count are set
    long first = 0;                 // fixes[i] is at (first + i) * kStepS
    int count = 0;

    // distM along the path at atS, from nowS on. Until atS it is on its way there, back along the
    // path at the speed it has at distM; with distM 0 it waits at the start, on the ground. limitKt
    // and gsKt as for secondsToGo.
    void followPath(const TrafficPath& path, double distM, double atS, double nowS,
                    double limitKt = 0, double gsKt = 0);
    // Straight on as it is now (enroute, placed, the player).
    void straight(const TrafficPose& pose, double nowS, double durationS);
};

// False when from fromS on the two are ever within both sepNm and sepFt while both fly. Between
// fixes both move in straight lines.
bool tracksClear(const FlightTrack& a, const FlightTrack& b, double fromS, double sepNm,
                 double sepFt);

}  // namespace fsim::traffic

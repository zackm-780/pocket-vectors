#pragma once
// A3: traffic near the player (TRAFFIC.md section 9). The prediction, the TRAFFIC alert, and how an
// aircraft gives way: an offset from its path that grows, holds and shrinks to nothing again, so the
// path is never touched. Everything here is plain arithmetic on poses, at 10 Hz of sim time.

#include <array>
#include <cstdint>

#include "core/TerrainQuery.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr double kNearNm = 0.3, kNearFt = 500;  // too close (TRAFFIC.md section 9)
constexpr double kAlertS = 30, kGiveWayS = 45;  // how far ahead each looks
// Between traffic, the 0.5 NM and 500 ft that are promised; with airport traffic a margin on top,
// as that turns and climbs.
constexpr double kBetweenNm = 0.5, kBetweenFt = kNearFt;
constexpr double kAirportNm = 0.65, kAirportFt = 650;
constexpr double kAirportS = 90;     // and looks further ahead: a jet going round is fast
constexpr double kQuietAglFt = 400;  // no alert below this on final

// The aircraft seen from the player, both going straight on, in a flat frame on the player.
struct RelativeMotion {
    double eastM = 0, northM = 0, upFt = 0;  // aircraft minus player
    double eastMps = 0, northMps = 0, upFps = 0;
};
RelativeMotion relativeMotion(const TrafficPose& pose, const PlayerView& player);

// The time in [0, horizonS] during which they are within radiusNm sideways and within heightFt in
// height. Exact, no time steps.
struct Encounter {
    bool conflict = false;
    double startS = 0, endS = 0;
};
Encounter predict(const RelativeMotion& m, double radiusNm, double heightFt, double horizonS);

// ---- the alert ----------------------------------------------------------------------------------

int clockPosition(double relBearingRad);  // 1..12, 12 = ahead
// "TRAFFIC 2 O'CLOCK LOW 0.8 NM": from the player's heading; HIGH / LOW beyond 300 ft, else LEVEL.
void formatTraffic(char* out, int n, const TrafficPose& pose, const PlayerView& player);

class TrafficAlert {
public:
    void reset();  // a new flight; count() goes on
    void update(const std::array<TrafficAircraft, kMaxTraffic>& pool, const PlayerView& player,
                bool onFinal, double simTimeS);
    bool active() const { return active_; }
    const char* text() const { return active_ ? text_ : ""; }
    std::uint32_t aircraftId() const { return active_ ? id_ : 0; }
    unsigned count() const { return count_; }  // alerts so far; one more = say it once

private:
    // What is remembered of the aircraft in a slot.
    struct Memory {
        std::uint32_t id = 0;
        double sinceS = 0, lastS = 0;  // a threat from, and at the latest
        bool threat = false, told = false;
    };
    std::array<Memory, kMaxTraffic> memory_{};
    char text_[40] = {0};
    bool active_ = false;
    std::uint32_t id_ = 0;             // the aircraft shown
    double shownS_ = 0, textedS_ = 0;  // the last threat shown, and the last text made
    unsigned count_ = 0;
};

// ---- giving way ---------------------------------------------------------------------------------

// How far off its path an aircraft is, and where it is heading with that. All zero: on the path.
struct GiveWay {
    bool active = false;
    double eastM = 0, northM = 0, upFt = 0;       // off the path now
    double eastMps = 0, northMps = 0, upFps = 0;  // and how fast it changes
    double wantUpFt = 0, wantRightM = 0;          // where to (right of the path's track)
    double rollRad = 0;                           // the bank of the sidestep, for the picture
    double clearS = 0;                            // how long there has been no conflict
    double floorFt = 0;                           // the lowest height over the terrain ahead
    double floorAgeS = 0;                         // when that was looked up
    double startFt = 0;                           // the height a climb began to give way at
    bool holds = false;                           // and may go back down to
};

// The same moment with one of the two on the chord to where its path takes it, which shows a turn
// before straight lines do. onPath: the aircraft giving way; other: the one given way to.
struct Ahead {
    TrafficPose onPath;
    PlayerView other;
};

// What stepGiveWay acts on: the path, or the place off it, comes within nearNm and nearFt of
// `other` in the next kGiveWayS. offPath: the aircraft, where it is, seen from `other`.
bool nearConflict(const GiveWay& g, const TrafficPose& onPath, double pathRiseFps,
                  const PlayerView& other, double nearNm = kNearNm,
                  RelativeMotion* offPath = nullptr, double nearFt = kNearFt,
                  const Ahead* ahead = nullptr,  // then whichever conflict starts first
                  double horizonS = kGiveWayS);

// One tick of kTrafficTickS for an aircraft whose path is at onPath and has just risen at
// pathRiseFps: looks for a conflict, chooses where to go and moves the offset. !mayGiveWay (on the
// ground, or the player is): only back to the path. A5: "player" may be other traffic, with a wider
// nearNm and nearFt; the pass and the sidestep grow with them.
void stepGiveWay(GiveWay& g, const TrafficPose& onPath, double pathRiseFps, const TrafficType& type,
                 const PlayerView& player, bool mayGiveWay, const TerrainQuery& terrain,
                 double nearNm = kNearNm, double nearFt = kNearFt, const Ahead* ahead = nullptr,
                 double horizonS = kGiveWayS,
                 bool mayLevelOff = false);  // a climb may stop, also below the terrain floor

// The pose off the path.
TrafficPose displaced(const TrafficPose& onPath, const GiveWay& g, double pathRiseFps);

}  // namespace fsim::traffic

#include "traffic/Conflict.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim::traffic {
namespace {

// The alert.
constexpr double kLastsS = 1.0;    // a threat counts after this long ...
constexpr double kAtOnceS = 10.0;  // ... or at once when it is this close
constexpr double kForgetS = 30.0;  // no threat for this long: it may be announced again
constexpr double kStaysS = 5.0;    // shown this long after the threat
constexpr double kTextS = 1.0;     // the text is made again this often
constexpr double kLevelFt = 300;

// Giving way.
constexpr double kClearNm = 0.4, kClearFt = 600;  // the pass, and what the way back keeps
constexpr double kLookS = 120, kPassS = 30;       // the window of the pass
constexpr double kReactS = 2.0;                   // before a height change shows
constexpr double kMinChangeFt = 500, kMaxChangeFt = 1000;
constexpr double kBiasFt = 100;  // for the direction already taken
constexpr double kSideNm = 0.45, kMaxSideNm = 0.5;
constexpr double kHoldS = 5.0;           // clear for this long before the way back
constexpr double kVertAccelFtps2 = 3.2;  // 0.1 g
constexpr double kSideAccelMps2 = 0.364 * kStdGravityMps2;  // g tan 20 deg
constexpr double kMaxSideMps = 60, kSideSpeedFrac = 0.4;
constexpr double kRollRateRps = degToRad(15);
constexpr double kMaxBankRad = degToRad(25);
constexpr double kFloorClearFt = 1000, kFloorAheadS = 90, kFloorPeriodS = 1.0;
constexpr double kStayFt = 300;  // below, for a climb to end there
constexpr double kEaseFt = 60;   // under where it began: a climb takes this long to stop
constexpr double kStayAglFt = 500;
constexpr double kTakingOffFpm = 200;
constexpr int kFloorSamples = 12;
constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;

// An angle in [0, 2 pi) that stays below it as a float.
float compassRad(double rad) {
    const float r = static_cast<float>(wrap2Pi(rad));
    return r < static_cast<float>(kTwoPi) ? r : 0.0f;
}

// How fast the offset may rise and sink: what the type does, less what the path already does.
struct Rates {
    double upFps = 0, downFps = 0;
};

double floorFt(const TrafficPose& onPath, const TerrainQuery& terrain) {
    double highestM = -1e9;
    for (int i = 0; i <= kFloorSamples; ++i) {
        const double aheadM = ktToMps(onPath.gsKt) * kFloorAheadS * i / kFloorSamples;
        double latDeg = 0, lonDeg = 0;
        destinationPoint(onPath.latDeg, onPath.lonDeg, onPath.trackTrueRad, aheadM, latDeg, lonDeg);
        highestM = std::max(highestM, double(terrain.elevationM(latDeg, lonDeg)));
    }
    return mToFt(highestM) + kFloorClearFt;
}

double rightM(const GiveWay& g, double trackRad) {
    return g.eastM * std::cos(trackRad) - g.northM * std::sin(trackRad);
}

// Keep what there is: a way back that has begun stops.
void hold(GiveWay& g, double trackRad) {
    if (g.wantUpFt == 0) g.wantUpFt = g.upFt;
    if (g.wantRightM == 0) g.wantRightM = rightM(g, trackRad);
}

// A sidestep to pass kSideNm away, as far as moving across the path can do that.
// behind: the side to pass behind one that crosses faster than a sidestep goes, 0 for none.
void chooseSide(GiveWay& g, const TrafficPose& onPath, const RelativeMotion& m, double widerNm,
                double behind) {
    const double nE = std::cos(onPath.trackTrueRad), nN = -std::sin(onPath.trackTrueRad);
    const double speed = std::hypot(m.eastMps, m.northMps);
    double missM = 0;  // at the closest point, along the direction a step to the right moves it
    double gain = 1;   // and by how much per metre of step
    if (speed < 2) {
        const double side = nE * m.eastM + nN * m.northM >= 0 ? 1 : -1;
        missM = side * std::hypot(m.eastM, m.northM);
    } else {
        const double uE = m.eastMps / speed, uN = m.northMps / speed;
        const double tS = std::max(0.0, -(m.eastM * uE + m.northM * uN) / speed);
        const double along = nE * uE + nN * uN;
        const double kE = nE - uE * along, kN = nN - uN * along;
        gain = std::hypot(kE, kN);
        if (gain < 0.2) return;
        missM = ((m.eastM + m.eastMps * tS) * kE + (m.northM + m.northMps * tS) * kN) / gain;
    }
    // A side once taken is kept.
    const double side = g.wantRightM != 0 ? std::copysign(1.0, g.wantRightM)
                        : behind != 0     ? behind
                        : missM < -10     ? -1
                                          : 1;
    const double needM = nmToM(kSideNm + widerNm) - side * missM;
    if (needM <= 0) return;
    const double maxM = nmToM(kMaxSideNm + widerNm);
    const double wantM =
        std::clamp(rightM(g, onPath.trackTrueRad) + side * needM / gain, -maxM, maxM);
    if (g.wantRightM == 0 || side * wantM > side * g.wantRightM) g.wantRightM = wantM;
}

// Up or down, whichever misses by more by the time they pass, and aside when that is not enough.
void chooseTargets(GiveWay& g, const TrafficPose& onPath, const RelativeMotion& m,
                   const Rates& rates, double widerNm, double nearFt, double behind) {
    const double clearFt = kClearFt + (nearFt - kNearFt);
    const Encounter pass = predict(m, kClearNm + widerNm, 1e9, kLookS);
    const double inS = pass.startS, outS = std::min(pass.endS, pass.startS + kPassS);
    const double inFt = m.upFt + m.upFps * inS, outFt = m.upFt + m.upFps * outS;
    if (!pass.conflict || std::min(inFt, outFt) >= clearFt || std::max(inFt, outFt) <= -clearFt) {
        hold(g, onPath.trackTrueRad);
        return;
    }
    const double roomUpFt = std::max(0.0, kMaxChangeFt - g.upFt);
    // One that climbs toward the other from well below only has to stop, which it surely can, also
    // under the terrain floor; how long its path goes on climbing, the straight lines do not know.
    const bool stay = g.startFt < 1e8 && m.upFps > 0 && m.upFt <= -kStayFt;
    if (stay) {
        g.holds = true;
        g.floorFt = std::min(g.floorFt, g.startFt);
    }
    // Stopping a climb gains on the path for as long as that goes on.
    const double risingFt = g.holds ? std::max(0.0, m.upFps) * inS : 0;
    const double roomDownFt = std::max(
        0.0, std::min(kMaxChangeFt + g.upFt, onPath.altMslFt + g.upFt - g.floorFt + risingFt));
    const auto gainFt = [](double tS, double fps, double roomFt) {
        return std::min(roomFt, fps * std::max(0.0, tS - kReactS));
    };
    const double missUpFt = std::min(inFt + gainFt(inS, rates.upFps, roomUpFt),
                                     outFt + gainFt(outS, rates.upFps, roomUpFt));
    const double missDownFt = std::min(gainFt(inS, rates.downFps, roomDownFt) - inFt,
                                       gainFt(outS, rates.downFps, roomDownFt) - outFt);
    // More than clearFt is no better: then away from the player, to the side it is on already,
    // rather than through the player's height for a bigger miss that a faster rate would give.
    const double scoreUp = std::min(missUpFt, clearFt) + (g.wantUpFt > 0 ? kBiasFt : 0);
    const double scoreDown = std::min(missDownFt, clearFt) + (g.wantUpFt < 0 ? kBiasFt : 0);
    const bool up =
        !stay && (std::fabs(scoreUp - scoreDown) < 1 ? inFt + outFt >= 0 : scoreUp > scoreDown);
    if (up) {
        const double wantFt =
            std::clamp(g.upFt + clearFt - std::min(inFt, outFt), kMinChangeFt, kMaxChangeFt);
        g.wantUpFt = std::max(wantFt, g.wantUpFt);  // only grows
    } else {
        double wantFt =
            -std::clamp(-g.upFt + clearFt + std::max(inFt, outFt), kMinChangeFt, kMaxChangeFt);
        wantFt = std::max(wantFt, g.upFt - roomDownFt);
        g.wantUpFt = std::min(wantFt, g.wantUpFt);
    }
    if (std::max(missUpFt, missDownFt) < nearFt) chooseSide(g, onPath, m, widerNm, behind);
}

// Back to the path, but only while the way there is clear of the player.
void goBack(GiveWay& g, const TrafficPose& onPath, const RelativeMotion* m, const Rates& rates,
            double widerNm, double nearFt) {
    if (m) {
        RelativeMotion back = *m;
        const double upFt = std::fabs(g.upFt), sideM = std::hypot(g.eastM, g.northM);
        double upFps =
            std::min(std::sqrt(kVertAccelFtps2 * upFt), g.upFt > 0 ? rates.downFps : rates.upFps);
        const double sideMps = std::min({std::sqrt(kSideAccelMps2 * sideM), kMaxSideMps,
                                         kSideSpeedFrac * ktToMps(onPath.gsKt)});
        const double backS = std::max(upFt / std::max(upFps, 1.0), sideM / std::max(sideMps, 1.0));
        back.upFps += g.upFt > 0 ? -upFps : upFps;
        if (sideM > 0) {
            back.eastMps -= g.eastM / sideM * sideMps;
            back.northMps -= g.northM / sideM * sideMps;
        }
        if (predict(back, kClearNm + widerNm, kClearFt + (nearFt - kNearFt),
                    std::min(kGiveWayS, backS))
                .conflict) {
            g.wantUpFt = g.upFt;
            g.wantRightM = rightM(g, onPath.trackTrueRad);
            return;
        }
    }
    g.wantUpFt = g.wantRightM = 0;
}

// Towards wantUpFt: speeding up and braking at a limited rate, and never faster than the type.
void moveVertical(GiveWay& g, const Rates& rates) {
    constexpr double dt = kTrafficTickS;
    const double leftFt = std::fabs(g.wantUpFt - g.upFt);
    const double fps = std::copysign(std::min(std::sqrt(kVertAccelFtps2 * leftFt), leftFt / dt),
                                     g.wantUpFt - g.upFt);
    const double step = kVertAccelFtps2 * dt;
    g.upFps =
        std::clamp(g.upFps + std::clamp(fps - g.upFps, -step, step), -rates.downFps, rates.upFps);
    g.upFt += g.upFps * dt;
    if (std::fabs(g.wantUpFt - g.upFt) < 1e-3 && std::fabs(g.upFps) <= step) {
        g.upFt = g.wantUpFt;
        g.upFps = 0;
    }
}

// The same for the offset over the ground, which chases wantRightM beside the present track.
void moveSideways(GiveWay& g, const TrafficPose& onPath) {
    constexpr double dt = kTrafficTickS;
    const double nE = std::cos(onPath.trackTrueRad), nN = -std::sin(onPath.trackTrueRad);
    const double toE = g.wantRightM * nE, toN = g.wantRightM * nN;
    const double leftE = toE - g.eastM, leftN = toN - g.northM;
    const double leftM = std::hypot(leftE, leftN);
    const double mps = std::min({std::sqrt(kSideAccelMps2 * leftM), leftM / dt, kMaxSideMps,
                                 kSideSpeedFrac * ktToMps(onPath.gsKt)});
    double dE = (leftM > 0 ? leftE / leftM * mps : 0) - g.eastMps;
    double dN = (leftM > 0 ? leftN / leftM * mps : 0) - g.northMps;
    const double change = std::hypot(dE, dN), step = kSideAccelMps2 * dt;
    if (change > step) {
        dE *= step / change;
        dN *= step / change;
    }
    g.eastMps += dE;
    g.northMps += dN;
    g.eastM += g.eastMps * dt;
    g.northM += g.northMps * dt;
    const double bankRad = std::atan((dE * nE + dN * nN) / dt / kStdGravityMps2);
    const double roll = kRollRateRps * dt;
    g.rollRad += std::clamp(bankRad - g.rollRad, -roll, roll);
    if (std::hypot(toE - g.eastM, toN - g.northM) < 1e-3 &&
        std::hypot(g.eastMps, g.northMps) <= step) {
        g.eastM = toE;
        g.northM = toN;
        g.eastMps = g.northMps = 0;
    }
}

}  // namespace

RelativeMotion relativeMotion(const TrafficPose& pose, const PlayerView& player) {
    const double distM = greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double brgRad =
        initialBearingTrueRad(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double gs = ktToMps(pose.gsKt), playerGs = ktToMps(player.gsKt);
    RelativeMotion m;
    m.eastM = distM * std::sin(brgRad);
    m.northM = distM * std::cos(brgRad);
    m.upFt = pose.altMslFt - player.altMslFt;
    m.eastMps = gs * std::sin(pose.trackTrueRad) - playerGs * std::sin(player.trackTrueRad);
    m.northMps = gs * std::cos(pose.trackTrueRad) - playerGs * std::cos(player.trackTrueRad);
    m.upFps = (pose.vsFpm - player.vsFpm) / 60.0;
    return m;
}

// The times they are too close sideways and the times they are too close in height, and where the
// two overlap.
Encounter predict(const RelativeMotion& m, double radiusNm, double heightFt, double horizonS) {
    const double radiusM = nmToM(radiusNm);
    constexpr double kForeverS = 1e12;
    double fromS = -kForeverS, toS = kForeverS;
    const double a = m.eastMps * m.eastMps + m.northMps * m.northMps;
    const double b = 2.0 * (m.eastM * m.eastMps + m.northM * m.northMps);
    const double c = m.eastM * m.eastM + m.northM * m.northM - radiusM * radiusM;
    if (a < 1e-9) {
        if (c >= 0) return {};
    } else {
        const double disc = b * b - 4.0 * a * c;
        if (disc <= 0) return {};
        fromS = (-b - std::sqrt(disc)) / (2.0 * a);
        toS = (-b + std::sqrt(disc)) / (2.0 * a);
    }
    if (std::fabs(m.upFps) < 1e-9) {
        if (std::fabs(m.upFt) >= heightFt) return {};
    } else {
        const double t1 = (-heightFt - m.upFt) / m.upFps;
        const double t2 = (heightFt - m.upFt) / m.upFps;
        fromS = std::max(fromS, std::min(t1, t2));
        toS = std::min(toS, std::max(t1, t2));
    }
    if (!(fromS < toS && toS > 0 && fromS < horizonS)) return {};
    return {true, std::max(fromS, 0.0), std::min(toS, horizonS)};
}

int clockPosition(double relBearingRad) {
    const int hour = static_cast<int>(std::lround(radToDeg(wrap2Pi(relBearingRad)) / 30.0)) % 12;
    return hour == 0 ? 12 : hour;
}

void formatTraffic(char* out, int n, const TrafficPose& pose, const PlayerView& player) {
    const double brgRad =
        initialBearingTrueRad(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double distNm =
        mToNm(greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg));
    const double upFt = pose.altMslFt - player.altMslFt;
    const char* height = upFt > kLevelFt ? "HIGH" : upFt < -kLevelFt ? "LOW" : "LEVEL";
    std::snprintf(out, static_cast<size_t>(n), "TRAFFIC %d O'CLOCK %s %.1f NM",
                  clockPosition(brgRad - player.headingTrueRad), height, distNm);
}

void TrafficAlert::reset() {
    memory_ = {};
    active_ = false;
    id_ = 0;
    text_[0] = '\0';
}

void TrafficAlert::update(const std::array<TrafficAircraft, kMaxTraffic>& pool,
                          const PlayerView& player, bool onFinal, double simTimeS) {
    if (player.onGround || (onFinal && player.altAglFt < kQuietAglFt)) {
        for (Memory& mem : memory_) mem.threat = false;
        active_ = false;
        return;
    }
    int best = -1;
    double bestStartS = 0, bestM = 0;
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = pool[static_cast<size_t>(i)];
        Memory& mem = memory_[static_cast<size_t>(i)];
        if (a.id != mem.id) mem = {a.id, 0, 0, false, false};
        if (!a.active() || a.cur.onGround) {
            mem.threat = false;
            continue;
        }
        const RelativeMotion m = relativeMotion(a.cur, player);
        const Encounter e = predict(m, kNearNm, kNearFt, kAlertS);
        if (!e.conflict) {
            mem.threat = false;
            continue;
        }
        if (!mem.threat) mem.sinceS = simTimeS;
        if (mem.told && simTimeS - mem.lastS > kForgetS) mem.told = false;
        mem.threat = true;
        mem.lastS = simTimeS;
        if (simTimeS - mem.sinceS < kLastsS - 1e-6 && e.startS >= kAtOnceS) continue;
        const double distM = std::hypot(m.eastM, m.northM);
        if (best < 0 || e.startS < bestStartS || (e.startS == bestStartS && distM < bestM)) {
            best = i;
            bestStartS = e.startS;
            bestM = distM;
        }
    }

    const TrafficAircraft* shown = nullptr;
    bool changed = false;
    if (best >= 0) {
        shown = &pool[static_cast<size_t>(best)];
        Memory& mem = memory_[static_cast<size_t>(best)];
        if (!mem.told) ++count_;
        mem.told = true;
        changed = !active_ || shown->id != id_;
        active_ = true;
        id_ = shown->id;
        shownS_ = simTimeS;
    } else if (active_) {
        if (simTimeS - shownS_ >= kStaysS) active_ = false;
        for (const TrafficAircraft& a : pool)
            if (a.id == id_) shown = &a;
    }
    if (active_ && shown && (changed || simTimeS - textedS_ >= kTextS - 1e-6)) {
        formatTraffic(text_, sizeof text_, shown->cur, player);
        textedS_ = simTimeS;
    }
}

bool nearConflict(const GiveWay& g, const TrafficPose& onPath, double pathRiseFps,
                  const PlayerView& other, double nearNm, RelativeMotion* offPath, double nearFt,
                  const Ahead* ahead, double horizonS) {
    // The motion off the path, and when the path or the place off it first conflicts.
    const auto look = [&](const TrafficPose& pose, double riseFps, const PlayerView& them,
                          RelativeMotion& m, double& startS) {
        m = relativeMotion(pose, them);
        m.upFps = riseFps - them.vsFpm / 60.0;  // what the path really does
        const Encounter path = predict(m, nearNm, nearFt, horizonS);
        m.eastM += g.eastM;
        m.northM += g.northM;
        m.upFt += g.upFt;
        const Encounter off = g.active ? predict(m, nearNm, nearFt, horizonS) : Encounter{};
        startS = horizonS;
        if (path.conflict) startS = path.startS;
        if (off.conflict) startS = std::min(startS, off.startS);
        return path.conflict || off.conflict;
    };
    RelativeMotion m;
    double startS = 0;
    bool bad = look(onPath, pathRiseFps, other, m, startS);
    if (ahead) {
        RelativeMotion turned;
        double turnedS = 0;
        if (look(ahead->onPath, ahead->onPath.vsFpm / 60.0, ahead->other, turned, turnedS) &&
            (!bad || turnedS < startS)) {
            m = turned;
            bad = true;
        }
    }
    if (offPath) *offPath = m;
    return bad;
}

void stepGiveWay(GiveWay& g, const TrafficPose& onPath, double pathRiseFps, const TrafficType& type,
                 const PlayerView& player, bool mayGiveWay, const TerrainQuery& terrain,
                 double nearNm, double nearFt, const Ahead* ahead, double horizonS,
                 bool mayLevelOff) {
    constexpr double dt = kTrafficTickS;
    const double widerNm = nearNm - kNearNm;  // exactly 0 for the player
    RelativeMotion m;
    const bool bad = mayGiveWay && nearConflict(g, onPath, pathRiseFps, player, nearNm, &m, nearFt,
                                                ahead, horizonS);
    if (!g.active && !bad) return;

    const Rates rates{std::max(0.0, type.climbFpm / 60.0 - pathRiseFps),
                      std::max(0.0, type.descentFpm / 60.0 + pathRiseFps)};
    g.floorAgeS += dt;
    const bool climbs = pathRiseFps > 1 || (pathRiseFps > -1 && ahead && ahead->onPath.vsFpm > 200);
    const bool level = std::fabs(player.vsFpm) < 200;  // and the other stays where it is
    if (!g.active)  // and it is well up already: nobody stops a climb close to the ground
        g.startFt = mayLevelOff && climbs && level &&
                            onPath.altMslFt > floorFt(onPath, terrain) - kFloorClearFt + kStayAglFt
                        ? onPath.altMslFt - kEaseFt
                        : 1e9;
    if (!g.active || g.floorAgeS >= kFloorPeriodS - 1e-6) {
        g.floorFt = std::min(floorFt(onPath, terrain), g.holds ? g.startFt : 1e9);
        g.floorAgeS = 0;
    }
    g.active = true;
    if (bad) {
        g.clearS = 0;
        Rates left = rates;  // no climb to add where the path is about to climb itself
        if (mayLevelOff && ahead) {
            const double comingFps = ahead->onPath.vsFpm / 60.0 - pathRiseFps;
            left.upFps = std::max(0.0, rates.upFps - std::max(0.0, comingFps));
        }
        // The other's speed across the path, to the right. One that climbs up from below is taking
        // off and still speeds up: it gets there sooner than its speed says.
        const double acrossMps =
            ktToMps(player.gsKt) * std::sin(player.trackTrueRad - onPath.trackTrueRad);
        const bool outrun = player.vsFpm > kTakingOffFpm && player.altMslFt < onPath.altMslFt &&
                            std::fabs(acrossMps) > kSideSpeedFrac * ktToMps(onPath.gsKt);
        const double behind = mayLevelOff && outrun ? std::copysign(1.0, -acrossMps) : 0.0;
        chooseTargets(g, onPath, m, left, widerNm, nearFt, behind);
    } else {
        g.clearS += dt;
        if (g.clearS >= kHoldS)
            goBack(g, onPath, mayGiveWay ? &m : nullptr, rates, widerNm, nearFt);
    }
    // Also when the terrain has risen under a descent already made.
    g.wantUpFt = std::max(g.wantUpFt, std::min(0.0, g.floorFt - onPath.altMslFt));
    moveVertical(g, rates);
    moveSideways(g, onPath);
    if (!bad && g.wantUpFt == 0 && g.wantRightM == 0 && g.upFt == 0 && g.upFps == 0 &&
        g.eastM == 0 && g.northM == 0 && g.eastMps == 0 && g.northMps == 0 && g.rollRad == 0)
        g = {};
}

TrafficPose displaced(const TrafficPose& onPath, const GiveWay& g, double pathRiseFps) {
    TrafficPose p = onPath;
    p.latDeg += g.northM / kMPerDeg;
    p.lonDeg = wrap180(p.lonDeg + g.eastM / (kMPerDeg * std::cos(degToRad(onPath.latDeg))));
    p.altMslFt += g.upFt;
    const double gs = ktToMps(onPath.gsKt);
    const double e = gs * std::sin(onPath.trackTrueRad) + g.eastMps;
    const double n = gs * std::cos(onPath.trackTrueRad) + g.northMps;
    const double newGs = std::hypot(e, n);
    if (newGs > 0.1) {
        const double turnRad = wrapPi(std::atan2(e, n) - onPath.trackTrueRad);
        p.trackTrueRad = compassRad(onPath.trackTrueRad + turnRad);
        p.headingTrueRad = compassRad(onPath.headingTrueRad + turnRad);
    }
    p.gsKt = static_cast<float>(mpsToKt(newGs));
    const double riseFps = pathRiseFps + g.upFps;
    p.vsFpm = static_cast<float>(riseFps * 60.0);
    p.pitchRad +=
        static_cast<float>(std::atan2(ftToM(riseFps), newGs) - std::atan2(ftToM(pathRiseFps), gs));
    p.rollRad = static_cast<float>(std::clamp(p.rollRad + g.rollRad, -kMaxBankRad, kMaxBankRad));
    return p;
}

}  // namespace fsim::traffic

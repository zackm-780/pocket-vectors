// The pool, the tick, the eviction order and the events. Where enroute traffic comes from is in
// EnrouteTraffic.cpp.

#include "traffic/TrafficSystem.h"

#include <algorithm>
#include <cmath>

#include "core/Log.h"
#include "core/Units.h"

namespace fsim::traffic {
namespace {

constexpr std::uint32_t kTicksPerSecond = 10;
// The phases of an enroute attempt and of the refresh of an airport list, the two dearest jobs. Slot
// i looks ahead on phase (10 - i) % 10, and enroute aircraft sit in the low slots: neither job may
// fall on 0, 9, 8 or 7.
constexpr std::uint32_t kAttemptPhase = 2;
constexpr std::uint32_t kRefreshPhase = 5;
constexpr double kMinWaitS = 5.0, kMaxWaitS = 30.0;  // between enroute aircraft
constexpr double kOnGroundFt = 10.0;                 // lower than this is on the ground
constexpr double kGearDownFt = 1000.0;
constexpr double kShortLegM = 100.0;  // nearer the start, a great circle's track is its first one
// Enroute aircraft give way to other traffic as to the player, only wider (Conflict.h).
struct Margin {
    double nm, ft, aheadS;
};
Margin marginTo(const TrafficAircraft& other) {
    if (other.state == TrafficState::Enroute) return {kBetweenNm, kBetweenFt, kGiveWayS};
    return {kAirportNm, kAirportFt, kAirportS};
}
constexpr std::uint32_t kAvoidLookTicks = 5;  // a new one is looked for this often
constexpr double kTurnRad = degToRad(5);      // a path that turns less ahead counts as straight
constexpr double kClimbFpm = 400;

double distNm(const TrafficPose& pose, const PlayerView& player) {
    return mToNm(greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg));
}

// An angle in [0, 2 pi) that stays below it as a float.
float compassRad(double rad) {
    const float r = static_cast<float>(wrap2Pi(rad));
    return r < static_cast<float>(kTwoPi) ? r : 0.0f;
}

// Another aircraft, as giveWay sees the player.
PlayerView seenAs(const TrafficPose& p) {
    PlayerView v;
    v.latDeg = p.latDeg;
    v.lonDeg = p.lonDeg;
    v.altMslFt = p.altMslFt;
    v.gsKt = p.gsKt;
    v.vsFpm = p.vsFpm;
    v.trackTrueRad = p.trackTrueRad;
    v.headingTrueRad = p.headingTrueRad;
    v.onGround = p.onGround;
    return v;
}

// `pose` with the track, speed and climb of the chord to where its path takes it. False (pose as it
// is) without a turn ahead: then straight lines say as much. For other traffic a change of climb
// counts too.
bool onChord(const TrafficPose& pose, const TrafficPose& ahead, double aheadS, TrafficPose& out,
             bool climbs = false) {
    out = pose;
    if (aheadS <= 0) return false;
    const double vsFpm = (ahead.altMslFt - pose.altMslFt) / aheadS * 60.0;
    if (std::fabs(wrapPi(ahead.trackTrueRad - pose.trackTrueRad)) < kTurnRad &&
        !(climbs && std::fabs(vsFpm - pose.vsFpm) > kClimbFpm))
        return false;
    const double chordM = greatCircleDistM(pose.latDeg, pose.lonDeg, ahead.latDeg, ahead.lonDeg);
    out.trackTrueRad =
        compassRad(initialBearingTrueRad(pose.latDeg, pose.lonDeg, ahead.latDeg, ahead.lonDeg));
    out.headingTrueRad = out.trackTrueRad;
    out.gsKt = static_cast<float>(mpsToKt(chordM / aheadS));
    out.vsFpm = static_cast<float>(vsFpm);
    return true;
}

// The eviction order's groups; -1: never.
int evictionRank(const TrafficAircraft& a) {
    if (!a.active() || a.placed) return -1;
    if (a.state == TrafficState::Enroute) return 0;
    if (a.airportInactive) return 1;
    if (a.state == TrafficState::Departure) return 2;
    if (a.state == TrafficState::Pattern) return 3;
    return -1;
}

}  // namespace

std::uint64_t TrafficRng::next() {
    state_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

double TrafficRng::uniform() {
    return static_cast<double>(next() >> 11) * 0x1.0p-53;
}

double TrafficRng::uniform(double lo, double hi) {
    return lo + (hi - lo) * uniform();
}

int TrafficRng::index(int count) {
    return count < 1 ? 0 : static_cast<int>(next() % static_cast<std::uint64_t>(count));
}

bool evictable(const TrafficAircraft& a) {
    return evictionRank(a) >= 0;
}

bool evictBefore(const TrafficAircraft& a, double aDistNm, const TrafficAircraft& b,
                 double bDistNm) {
    const int ra = evictionRank(a), rb = evictionRank(b);
    if (ra < 0) return false;
    if (rb < 0 || ra < rb) return true;
    return ra == rb && aDistNm > bDistNm;
}

bool clearOfPlayer(const TrafficPose& pose, const PlayerView& player, double horizonS) {
    // A margin for the curve of the earth and of the two tracks.
    constexpr double kMarginNm = 0.2;
    RelativeMotion m = relativeMotion(pose, player);
    m.upFps = -player.vsFpm / 60.0;  // the aircraft is level
    return !predict(m, kSeparationNm + kMarginNm, kSeparationFt, horizonS).conflict;
}

bool wouldBeSeen(const TrafficPose& pose, float wingspanM, const PlayerView& player) {
    const double flatM = greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double slantM = std::hypot(flatM, ftToM(pose.altMslFt - player.altMslFt));
    if (slantM > wingspanM * kViewPxPerRad) return false;
    const double brgRad =
        initialBearingTrueRad(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    return std::fabs(wrapPi(brgRad - player.headingTrueRad)) <= degToRad(0.5 * kViewConeDeg);
}

void TrafficSystem::configure(const TrafficOptions& options, const NavDatabase& nav,
                              const TerrainQuery& terrain, const std::vector<TrafficType>& types,
                              const Callsigns& callsigns) {
    clearPool(simTimeS_);  // their type indices would not fit the new list
    density_ = options.density;
    wind_ = options.wind;
    nav_ = &nav;
    terrain_ = &terrain;
    types_ = types;
    callsigns_ = callsigns;
    callsigns_.bind(types_);
    placed_.clear();
    for (size_t i = 0; i < options.placed.size() && placed_.size() < kMaxTraffic; ++i) {
        const TrafficPlacement& p = options.placed[i];
        const int typeIndex = findTrafficType(types_, p.typeId);
        if (typeIndex < 0)
            LOG_WARN("traffic: ac%d: unknown aircraft type '%s', skipped",
                     p.number > 0 ? p.number : static_cast<int>(i) + 1, p.typeId.c_str());
        else
            placed_.push_back({p, typeIndex});
    }
    enabled_ = density_ != TrafficDensity::Off || !placed_.empty();
    lightFields_.clear();
    jetFields_.clear();
    otherFields_.clear();
    light_.made = jet_.made = false;
    // Also for placed aircraft alone: the alert asks whether the player is on a final.
    if (enabled_) listAirports();
}

void TrafficSystem::reset(const PlayerView& player, std::uint32_t seed, double simTimeS) {
    clearPool(simTimeS);
    counters_ = {};
    rng_ = TrafficRng(seed);
    ticks_ = 0;
    simTimeS_ = waitUntilS_ = simTimeS;
    removalCount_ = 0;
    light_.made = jet_.made = false;
    if (!enabled_) return;
    placeScenario(simTimeS);
    if (density_ != TrafficDensity::Off) fillEnroute(player, simTimeS);
}

void TrafficSystem::tick(const PlayerView& player, double simTimeS) {
    if (!enabled_) return;
    simTimeS_ = simTimeS;
    ++ticks_;

    for (int i = 0; i < kMaxTraffic; ++i) {
        TrafficAircraft& a = pool_[static_cast<size_t>(i)];
        if (!a.active()) continue;
        Slot& s = slots_[static_cast<size_t>(i)];
        a.prev = a.cur;
        const double wasFt = s.onPath.altMslFt;
        if (a.placed) {
            s.onPath =
                placedPose(placed_[static_cast<size_t>(s.placement)], s.placedOnGround, simTimeS);
        } else if (s.driven) {
            s.onPath = s.next;
        } else {
            s.distM = std::min(s.distM + ktToMps(s.onPath.gsKt) * kTrafficTickS, s.path.lengthM());
            s.onPath = s.path.sample(s.distM);
            finishPose(s.onPath, type(a.typeIndex), a.state);
            // Once a second each, spread over the ticks.
            if (s.onRoute && (ticks_ + static_cast<std::uint32_t>(i)) % kTicksPerSecond == 0)
                followRoute(i);
        }
        giveWay(i, player, (s.onPath.altMslFt - wasFt) / kTrafficTickS);
    }

    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = pool_[static_cast<size_t>(i)];
        if (!a.active()) continue;
        if (a.placed) {
            const int p = slots_[static_cast<size_t>(i)].placement;
            if (simTimeS >= placed_[static_cast<size_t>(p)].at.durationS) remove(i, simTimeS);
        } else if (!slots_[static_cast<size_t>(i)].driven && distNm(a.cur, player) > kRemoveNm &&
                   !pinned(a, player, simTimeS)) {
            remove(i, simTimeS);
        }
    }

    if (density_ == TrafficDensity::Off) return;
    if (enrouteCount() >= enrouteLimit() || count() >= poolLimit()) return;
    const std::uint32_t phase = ticks_ % kTicksPerSecond;
    if (phase == kRefreshPhase)
        refreshOneList(player);
    else if (phase == kAttemptPhase && simTimeS >= waitUntilS_)
        createEnroute(player, simTimeS, false);
}

void TrafficSystem::setParked(int group, const ParkedAircraft* aircraft, int count) {
    if (group < 0 || group >= kMaxParkedGroups) return;
    ParkedGroup& g = parked_[static_cast<size_t>(group)];
    int n = 0;
    for (int i = 0; i < std::min(count, kMaxParked); ++i)
        if (aircraft[i].typeIndex >= 0 && aircraft[i].typeIndex < typeCount())
            g.aircraft[static_cast<size_t>(n++)] = aircraft[i];
    if (n == 0 && g.count == 0) return;
    g.count = n;
    g.revision = ++parkedRevision_;

    // The means from the first one, so that the antimeridian does not matter.
    const TrafficPose first = n > 0 ? g.aircraft[0].pose : TrafficPose{};
    double latDeg = 0, lonDeg = 0, altFt = 0;
    for (int i = 0; i < n; ++i) {
        const TrafficPose& p = g.aircraft[static_cast<size_t>(i)].pose;
        latDeg += p.latDeg - first.latDeg;
        lonDeg += wrap180(p.lonDeg - first.lonDeg);
        altFt += p.altMslFt - first.altMslFt;
    }
    g.latDeg = first.latDeg + latDeg / std::max(n, 1);
    g.lonDeg = wrap180(first.lonDeg + lonDeg / std::max(n, 1));
    g.altMslFt = first.altMslFt + altFt / std::max(n, 1);

    double radiusM = 0;
    for (int i = 0; i < n; ++i) {
        const ParkedAircraft& a = g.aircraft[static_cast<size_t>(i)];
        const AircraftShape& s = type(a.typeIndex).shape;
        const double halfSizeM = 0.5 * std::max(s.spanM, s.lengthM) + std::fabs(s.midXM);
        const double awayM =
            std::hypot(greatCircleDistM(g.latDeg, g.lonDeg, a.pose.latDeg, a.pose.lonDeg),
                       ftToM(a.pose.altMslFt - g.altMslFt));
        radiusM = std::max(radiusM, awayM + halfSizeM);
    }
    g.radiusM = static_cast<float>(radiusM);
}

int TrafficSystem::count() const {
    int n = 0;
    for (const TrafficAircraft& a : pool_) n += a.active() ? 1 : 0;
    return n;
}

int TrafficSystem::poolLimit() const {
    return density_ == TrafficDensity::Light ? kMaxTrafficLight : kMaxTraffic;
}

int TrafficSystem::enrouteLimit() const {
    return density_ == TrafficDensity::Light ? kMaxEnrouteLight : kMaxEnroute;
}

// Where the aircraft really is: on its path, or off it to stay out of the player's way.
void TrafficSystem::giveWay(int slot, const PlayerView& player, double pathRiseFps) {
    TrafficAircraft& a = pool_[static_cast<size_t>(slot)];
    Slot& s = slots_[static_cast<size_t>(slot)];
    const bool held = a.placed && placed_[static_cast<size_t>(s.placement)].at.hold;
    if (!held) {
        // Not while the player is on the ground: arrivals must get past one who holds short.
        const bool may = !player.onGround && !s.onPath.onGround && a.state != TrafficState::Taxi &&
                         a.state != TrafficState::Parked && (!s.driven || s.mayGiveWay);
        PlayerView other;
        double nearNm = kBetweenNm, nearFt = kBetweenFt, aheadS = kGiveWayS;
        const bool enroute = a.state == TrafficState::Enroute && !a.placed && !s.driven;
        Ahead ahead;
        bool turning = s.driven && onChord(s.onPath, s.ahead, s.aheadS, ahead.onPath);
        ahead.other = player;
        if (enroute && !s.onPath.onGround &&
            trafficToAvoid(slot, pathRiseFps, other, nearNm, nearFt, aheadS, ahead, turning) &&
            !(may && nearConflict(s.giveWay, s.onPath, pathRiseFps, player))) {
            stepGiveWay(s.giveWay, s.onPath, pathRiseFps, type(a.typeIndex), other, true, *terrain_,
                        nearNm, nearFt, turning ? &ahead : nullptr, aheadS);
        } else if (may || s.giveWay.active) {
            stepGiveWay(s.giveWay, s.onPath, pathRiseFps, type(a.typeIndex), player, may, *terrain_,
                        kNearNm, kNearFt, turning ? &ahead : nullptr, kGiveWayS, s.driven);
        }
        if (!s.giveWay.active) s.avoidId = 0;
    }
    a.cur = s.giveWay.active ? displaced(s.onPath, s.giveWay, pathRiseFps) : s.onPath;
}

// The one to give way to among the other traffic: every airborne airport aircraft, and with one of
// those in the pool also enroute ones in a lower slot, so that of two only one moves. The one being
// avoided is kept while it conflicts, and after that for as long as the way back takes.
bool TrafficSystem::trafficToAvoid(int slot, double pathRiseFps, PlayerView& out, double& nearNm,
                                   double& nearFt, double& aheadS, Ahead& ahead, bool& turning) {
    Slot& s = slots_[static_cast<size_t>(slot)];
    // Among themselves only while there is airport traffic about; away from it they fly as before.
    const bool airport = std::any_of(pool_.begin(), pool_.end(), [](const TrafficAircraft& b) {
        return b.active() && b.state != TrafficState::Enroute;
    });
    const auto counts = [&](int i) {
        const TrafficAircraft& b = pool_[static_cast<size_t>(i)];
        if (i == slot || !b.active() || b.cur.onGround) return false;
        return b.state != TrafficState::Enroute || (airport && i < slot);
    };
    // The other on the chord of its path, when that turns.
    const auto turns = [&](int i, Ahead& out) {
        const Slot& b = slots_[static_cast<size_t>(i)];
        TrafficPose chord;
        if (!b.driven ||
            !onChord(pool_[static_cast<size_t>(i)].cur, b.ahead, b.aheadS, chord, true))
            return false;
        out = {s.onPath, seenAs(chord)};
        return true;
    };
    int kept = slotOf(s.avoidId);
    if (kept >= 0 && !counts(kept)) kept = -1;
    if (kept >= 0) {
        const TrafficAircraft& b = pool_[static_cast<size_t>(kept)];
        out = seenAs(b.cur);
        nearNm = marginTo(b).nm;
        nearFt = marginTo(b).ft;
        aheadS = marginTo(b).aheadS;
        turning = turns(kept, ahead);
        if (nearConflict(s.giveWay, s.onPath, pathRiseFps, out, nearNm, nullptr, nearFt,
                         turning ? &ahead : nullptr, aheadS))
            return true;
    }
    if ((ticks_ + static_cast<std::uint32_t>(slot)) % kAvoidLookTicks == 0) {
        double soonestS = 2 * kAirportS;
        std::uint32_t found = 0;
        for (int i = 0; i < kMaxTraffic; ++i) {
            if (!counts(i)) continue;
            const TrafficAircraft& b = pool_[static_cast<size_t>(i)];
            const PlayerView view = seenAs(b.cur);
            const Margin margin = marginTo(b);
            RelativeMotion off;
            Ahead there;
            const bool curving = turns(i, there);
            if (!nearConflict(s.giveWay, s.onPath, pathRiseFps, view, margin.nm, &off, margin.ft,
                              curving ? &there : nullptr, margin.aheadS))
                continue;
            // One that only the path conflicts with, not the place off it, comes last.
            const Encounter e = predict(off, margin.nm, margin.ft, margin.aheadS);
            const double startS = e.conflict ? e.startS : margin.aheadS;
            if (startS < soonestS) {
                soonestS = startS;
                found = b.id;
                out = view;
                nearNm = margin.nm;
                nearFt = margin.ft;
                aheadS = margin.aheadS;
                turning = curving;
                ahead = there;
            }
        }
        if (found != 0) {
            s.avoidId = found;
            return true;
        }
    }
    return kept >= 0 && s.giveWay.active;
}

// Whether, going straight on, it would come too close to one of the others.
bool TrafficSystem::inConflict(int slot) const {
    const TrafficPose& pose = pool_[static_cast<size_t>(slot)].cur;
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& b = pool_[static_cast<size_t>(i)];
        if (i != slot && b.active() && !b.cur.onGround &&
            nearConflict({}, pose, pose.vsFpm / 60.0, seenAs(b.cur), kAirportNm, nullptr,
                         kAirportFt))
            return true;
    }
    return false;
}

bool TrafficSystem::givingWay(int slot) const {
    return slot >= 0 && slot < kMaxTraffic && slots_[static_cast<size_t>(slot)].giveWay.active;
}

bool TrafficSystem::playerOnFinal(const PlayerView& player) const {
    return !player.onGround && playerFinals(player).count > 0;
}

TrafficPose TrafficSystem::pose(int slot, double alpha) const {
    if (slot < 0 || slot >= kMaxTraffic || !pool_[static_cast<size_t>(slot)].active()) return {};
    const TrafficAircraft& a = pool_[static_cast<size_t>(slot)];
    return interpolatePose(a.prev, a.cur, alpha);
}

bool TrafficSystem::pinned(const TrafficAircraft& a, const PlayerView& player,
                           double simTimeS) const {
    return simTimeS < a.pinnedUntilS || distNm(a.cur, player) <= kPinnedNm;
}

void TrafficSystem::pinUntil(std::uint32_t id, double simTimeS) {
    const int i = slotOf(id);
    if (i < 0) return;
    TrafficAircraft& a = pool_[static_cast<size_t>(i)];
    a.pinnedUntilS = std::max(a.pinnedUntilS, simTimeS);
}

std::uint32_t TrafficSystem::add(TrafficState state, int typeIndex, const TrafficPath& path,
                                 double distM, double simTimeS) {
    if (state == TrafficState::None || typeIndex < 0 || typeIndex >= typeCount() || path.empty() ||
        count() >= poolLimit())
        return 0;
    const double atM = std::clamp(distM, 0.0, path.lengthM());
    TrafficPose pose = path.sample(atM);
    finishPose(pose, type(typeIndex), state);
    const int i = activate(state, typeIndex, pose, false, simTimeS);
    slots_[static_cast<size_t>(i)].path = path;
    slots_[static_cast<size_t>(i)].distM = atM;
    return pool_[static_cast<size_t>(i)].id;
}

std::uint32_t TrafficSystem::addDriven(TrafficState state, int typeIndex, const TrafficPose& pose,
                                       double simTimeS) {
    if (state == TrafficState::None || typeIndex < 0 || typeIndex >= typeCount() ||
        count() >= poolLimit())
        return 0;
    const int i = activate(state, typeIndex, pose, false, simTimeS);
    slots_[static_cast<size_t>(i)].driven = true;
    slots_[static_cast<size_t>(i)].next = pose;
    return pool_[static_cast<size_t>(i)].id;
}

void TrafficSystem::drive(std::uint32_t id, const TrafficPose& next, bool mayGiveWay,
                          const TrafficPose* ahead, double aheadS) {
    const int i = slotOf(id);
    if (i < 0 || !slots_[static_cast<size_t>(i)].driven) return;
    slots_[static_cast<size_t>(i)].next = next;
    slots_[static_cast<size_t>(i)].mayGiveWay = mayGiveWay;
    slots_[static_cast<size_t>(i)].aheadS = ahead ? aheadS : 0;
    if (ahead) slots_[static_cast<size_t>(i)].ahead = *ahead;
}

bool TrafficSystem::removeDriven(std::uint32_t id, double simTimeS) {
    const int i = slotOf(id);
    if (i < 0 || !slots_[static_cast<size_t>(i)].driven) return false;
    remove(i, simTimeS);
    return true;
}

bool TrafficSystem::takeOffset(std::uint32_t id, TrafficPose& actual) {
    const int i = slotOf(id);
    if (i < 0) return false;
    Slot& s = slots_[static_cast<size_t>(i)];
    if (!s.driven || !s.giveWay.active) return false;
    actual = s.onPath = s.next = pool_[static_cast<size_t>(i)].cur;
    s.giveWay = {};
    return true;
}

void TrafficSystem::setState(std::uint32_t id, TrafficState state, double simTimeS) {
    const int i = slotOf(id);
    if (i < 0 || state == TrafficState::None) return;
    TrafficAircraft& a = pool_[static_cast<size_t>(i)];
    if (a.state == state) return;
    const TrafficState from = a.state;
    a.state = state;
    post(TrafficEventKind::StateChanged, a, from, simTimeS);
}

void TrafficSystem::setAirportInactive(std::uint32_t id, bool inactive) {
    const int i = slotOf(id);
    if (i >= 0) pool_[static_cast<size_t>(i)].airportInactive = inactive;
}

bool TrafficSystem::makeRoom(const PlayerView& player, double simTimeS) {
    const int n = count();
    if (n < poolLimit()) return true;
    if (n > poolLimit()) return false;  // placed aircraft over the limit: one less is not enough
    int best = -1;
    double bestNm = 0;
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = pool_[static_cast<size_t>(i)];
        if (!evictable(a) || pinned(a, player, simTimeS)) continue;
        const double d = distNm(a.cur, player);
        if (best < 0 || evictBefore(a, d, pool_[static_cast<size_t>(best)], bestNm)) {
            best = i;
            bestNm = d;
        }
    }
    if (best < 0) return false;
    remove(best, simTimeS);
    ++counters_.evicted;
    return true;
}

bool TrafficSystem::nextEvent(std::uint32_t& cursor, TrafficEvent& out) const {
    std::uint32_t pending = eventCount_ - cursor;
    if (pending == 0) return false;
    if (pending > kEventRing) cursor = eventCount_ - kEventRing;
    out = events_[cursor % kEventRing];
    ++cursor;
    return true;
}

// Takes the first free slot (there must be one).
int TrafficSystem::activate(TrafficState state, int typeIndex, const TrafficPose& pose, bool placed,
                            double simTimeS) {
    int i = 0;
    while (pool_[static_cast<size_t>(i)].active()) ++i;
    TrafficAircraft& a = pool_[static_cast<size_t>(i)];
    a = {};
    slots_[static_cast<size_t>(i)] = {};
    a.id = ++lastId_;
    a.typeIndex = typeIndex;
    // One draw, whatever the file holds: the call signs never change the traffic picture.
    callsigns_.make(typeIndex, rng_.next(), pool_, a.callSign);
    a.state = state;
    a.placed = placed;
    a.prev = a.cur = pose;
    slots_[static_cast<size_t>(i)].onPath = pose;
    ++counters_.created;
    post(TrafficEventKind::Created, a, TrafficState::None, simTimeS);
    if (!placed && state == TrafficState::Enroute) startWait(simTimeS);
    return i;
}

void TrafficSystem::remove(int slot, double simTimeS) {
    TrafficAircraft& a = pool_[static_cast<size_t>(slot)];
    removals_[static_cast<size_t>(removalCount_ % kRemovedRing)] = {a.cur.latDeg, a.cur.lonDeg,
                                                                    simTimeS};
    ++removalCount_;
    ++counters_.removed;
    post(TrafficEventKind::Removed, a, a.state, simTimeS);
    if (!a.placed && a.state == TrafficState::Enroute) startWait(simTimeS);
    a = {};
    slots_[static_cast<size_t>(slot)] = {};
}

void TrafficSystem::clearPool(double simTimeS) {
    for (int i = 0; i < kMaxTraffic; ++i) {
        TrafficAircraft& a = pool_[static_cast<size_t>(i)];
        if (!a.active()) continue;
        post(TrafficEventKind::Removed, a, a.state, simTimeS);
        a = {};
        slots_[static_cast<size_t>(i)] = {};
    }
    for (int i = 0; i < kMaxParkedGroups; ++i) setParked(i, nullptr, 0);
}

void TrafficSystem::post(TrafficEventKind kind, const TrafficAircraft& a, TrafficState from,
                         double simTimeS) {
    TrafficEvent& e = events_[eventCount_ % kEventRing];
    e.kind = kind;
    e.id = a.id;
    e.state = a.state;
    e.fromState = from;
    e.simTimeS = simTimeS;
    e.pose = a.cur;
    ++eventCount_;
}

int TrafficSystem::slotOf(std::uint32_t id) const {
    for (int i = 0; i < kMaxTraffic; ++i)
        if (id != 0 && pool_[static_cast<size_t>(i)].id == id) return i;
    return -1;
}

int TrafficSystem::enrouteCount() const {
    int n = 0;
    for (const TrafficAircraft& a : pool_)
        n += a.active() && !a.placed && a.state == TrafficState::Enroute ? 1 : 0;
    return n;
}

void TrafficSystem::startWait(double simTimeS) {
    waitUntilS_ = simTimeS + rng_.uniform(kMinWaitS, kMaxWaitS);
}

void TrafficSystem::placeScenario(double simTimeS) {
    for (size_t p = 0; p < placed_.size(); ++p) {
        const TrafficPlacement& at = placed_[p].at;
        if (!(simTimeS < at.durationS)) continue;
        const double aglFt = at.altMslFt - mToFt(terrain_->elevationM(at.latDeg, at.lonDeg));
        const bool onGround = aglFt < kOnGroundFt;
        const int i = activate(TrafficState::Enroute, placed_[p].typeIndex,
                               placedPose(placed_[p], onGround, simTimeS), true, simTimeS);
        slots_[static_cast<size_t>(i)].placement = static_cast<int>(p);
        slots_[static_cast<size_t>(i)].placedOnGround = onGround;
    }
}

// Straight and level from its start at sim time 0, along a great circle.
TrafficPose TrafficSystem::placedPose(const Placed& p, bool onGround, double simTimeS) const {
    const TrafficPlacement& at = p.at;
    TrafficPose pose;
    pose.latDeg = at.latDeg;
    pose.lonDeg = at.lonDeg;
    double trackRad = degToRad(at.trackTrueDeg);
    const double distM = ktToMps(at.gsKt) * simTimeS;
    if (distM > 0) {
        destinationPoint(at.latDeg, at.lonDeg, trackRad, distM, pose.latDeg, pose.lonDeg);
        if (distM > kShortLegM)
            trackRad = initialBearingTrueRad(pose.latDeg, pose.lonDeg, at.latDeg, at.lonDeg) + kPi;
    }
    // The nose points where the air moves past: the ground velocity less the wind's.
    double headingRad = trackRad;
    if (at.gsKt > 0) {
        const double fromRad = degToRad(wind_.fromTrueDeg);
        const double e = at.gsKt * std::sin(trackRad) + wind_.kt * std::sin(fromRad);
        const double n = at.gsKt * std::cos(trackRad) + wind_.kt * std::cos(fromRad);
        if (std::hypot(e, n) > 1e-6) headingRad = std::atan2(e, n);
    }
    pose.altMslFt = at.altMslFt;
    pose.trackTrueRad = compassRad(trackRad);
    pose.headingTrueRad = compassRad(headingRad);
    pose.gsKt = static_cast<float>(at.gsKt);
    pose.onGround = onGround;
    pose.gearDown =
        onGround || !type(p.typeIndex).retractableGear ||
        at.altMslFt - mToFt(terrain_->elevationM(pose.latDeg, pose.lonDeg)) < kGearDownFt;
    return pose;
}

// What the path does not know: gear and ground.
void TrafficSystem::finishPose(TrafficPose& pose, const TrafficType& t, TrafficState state) const {
    if (state == TrafficState::Enroute) {
        pose.onGround = false;
        pose.gearDown = !t.retractableGear;
        return;
    }
    const double aglFt = pose.altMslFt - mToFt(terrain_->elevationM(pose.latDeg, pose.lonDeg));
    pose.onGround = aglFt < kOnGroundFt;
    pose.gearDown = pose.onGround || !t.retractableGear || aglFt < kGearDownFt;
}

}  // namespace fsim::traffic

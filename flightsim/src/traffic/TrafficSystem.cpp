// The pool, the tick, the eviction order and the events. Where enroute traffic comes from is in
// EnrouteTraffic.cpp.

#include "traffic/TrafficSystem.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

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

double distNm(const TrafficPose& pose, const PlayerView& player) {
    return mToNm(greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg));
}

// An angle in [0, 2 pi) that stays below it as a float.
float compassRad(double rad) {
    const float r = static_cast<float>(wrap2Pi(rad));
    return r < static_cast<float>(kTwoPi) ? r : 0.0f;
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

// In a flat frame on the player, both moving in straight lines: the times they are too close
// sideways and the times they are too close in height, and whether the two overlap.
bool clearOfPlayer(const TrafficPose& pose, const PlayerView& player, double horizonS) {
    // A margin for the curve of the earth and of the two tracks.
    constexpr double kMarginNm = 0.2;
    const double radiusM = nmToM(kSeparationNm + kMarginNm);
    const double distM = greatCircleDistM(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double brgRad =
        initialBearingTrueRad(player.latDeg, player.lonDeg, pose.latDeg, pose.lonDeg);
    const double e = distM * std::sin(brgRad), n = distM * std::cos(brgRad);
    const double gs = ktToMps(pose.gsKt), playerGs = ktToMps(player.gsKt);
    const double we = gs * std::sin(pose.trackTrueRad) - playerGs * std::sin(player.trackTrueRad);
    const double wn = gs * std::cos(pose.trackTrueRad) - playerGs * std::cos(player.trackTrueRad);

    constexpr double kForeverS = 1e12;
    double fromS = -kForeverS, toS = kForeverS;
    const double a = we * we + wn * wn;
    const double b = 2.0 * (e * we + n * wn);
    const double c = e * e + n * n - radiusM * radiusM;
    if (a < 1e-9) {
        if (c >= 0) return true;
    } else {
        const double disc = b * b - 4.0 * a * c;
        if (disc <= 0) return true;
        fromS = (-b - std::sqrt(disc)) / (2.0 * a);
        toS = (-b + std::sqrt(disc)) / (2.0 * a);
    }

    const double dzFt = pose.altMslFt - player.altMslFt;
    const double wzFtps = -player.vsFpm / 60.0;  // the aircraft is level
    if (std::fabs(wzFtps) < 1e-9) {
        if (std::fabs(dzFt) >= kSeparationFt) return true;
    } else {
        const double t1 = (-kSeparationFt - dzFt) / wzFtps;
        const double t2 = (kSeparationFt - dzFt) / wzFtps;
        fromS = std::max(fromS, std::min(t1, t2));
        toS = std::min(toS, std::max(t1, t2));
    }
    const bool conflict = fromS < toS && toS > 0 && fromS < horizonS;
    return !conflict;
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
                              const TerrainQuery& terrain, const std::vector<TrafficType>& types) {
    clearPool(simTimeS_);  // their type indices would not fit the new list
    density_ = options.density;
    wind_ = options.wind;
    nav_ = &nav;
    terrain_ = &terrain;
    types_ = types;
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
    if (density_ != TrafficDensity::Off) listAirports();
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
        if (a.placed) {
            a.cur =
                placedPose(placed_[static_cast<size_t>(s.placement)], s.placedOnGround, simTimeS);
            continue;
        }
        s.distM = std::min(s.distM + ktToMps(a.cur.gsKt) * kTrafficTickS, s.path.lengthM());
        a.cur = s.path.sample(s.distM);
        finishPose(a.cur, type(a.typeIndex), a.state);
        // Once a second each, spread over the ticks.
        if (s.onRoute && (ticks_ + static_cast<std::uint32_t>(i)) % kTicksPerSecond == 0)
            followRoute(i);
    }

    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = pool_[static_cast<size_t>(i)];
        if (!a.active()) continue;
        if (a.placed) {
            const int p = slots_[static_cast<size_t>(i)].placement;
            if (simTimeS >= placed_[static_cast<size_t>(p)].at.durationS) remove(i, simTimeS);
        } else if (distNm(a.cur, player) > kRemoveNm && !pinned(a, player, simTimeS)) {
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
    const int i = findSlot(id);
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

void TrafficSystem::setState(std::uint32_t id, TrafficState state, double simTimeS) {
    const int i = findSlot(id);
    if (i < 0 || state == TrafficState::None) return;
    TrafficAircraft& a = pool_[static_cast<size_t>(i)];
    if (a.state == state) return;
    const TrafficState from = a.state;
    a.state = state;
    post(TrafficEventKind::StateChanged, a, from, simTimeS);
}

void TrafficSystem::setAirportInactive(std::uint32_t id, bool inactive) {
    const int i = findSlot(id);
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
    // A placeholder until the call signs of A4.
    std::snprintf(a.callSign, sizeof a.callSign, "N%03u",
                  static_cast<unsigned>(rng_.index(1000)) % 1000u);
    a.state = state;
    a.placed = placed;
    a.prev = a.cur = pose;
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

int TrafficSystem::findSlot(std::uint32_t id) const {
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

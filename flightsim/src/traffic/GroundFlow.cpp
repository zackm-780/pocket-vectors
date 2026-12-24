// The line that the moving aircraft of an airport stand in, and how each one drives.

#include <algorithm>
#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/GroundImpl.h"

namespace fsim::traffic {
namespace {

using ground::Way;
using world::Pt2;

constexpr double kAccelMps2 = 1, kBrakeMps2 = 1, kHardBrakeMps2 = 3;
constexpr double kThereM = 0.3;                // this close to its stop it is there
constexpr double kThereTurnRad = degToRad(2);  // ... unless that last bit of an arc turns it more
constexpr double kLookM = 40;                  // beyond braking and the gap, for others in the way
constexpr double kGapStepM = 4;                // of that look
constexpr long kLookEveryTicks = 5;
constexpr double kMustStepM = 2;    // of the places where one must be able to go
constexpr double kNetSlackM = 0.5;  // the sampling of one later in the line
constexpr double kNetStopM = 1;     // short of one that should not be in the way
constexpr double kDiscLookM = 150;  // for the player and obstacles ahead
constexpr double kDiscStepM = 2;
constexpr long kPlacesEveryTicks = 10;
constexpr double kPlaceMps = 5;          // of the times two need to where their ways meet
constexpr double kPlaceWorthS = 10;      // sooner: worth changing places
constexpr double kPlaceAgainS = 60;      // before the two change back
constexpr double kNotReleasedS = 10;     // standing for this long: it may be for ever
constexpr double kRingS = 10;            // waiting for each other
constexpr double kPushMps = ktToMps(5);  // of one that is pushed on
constexpr double kFarM = 1e9;

double distM(const Pt2& a, const Pt2& b) {
    const double e = b.eM - a.eM, n = b.nM - a.nM;
    return std::sqrt(e * e + n * n);
}
double radiusOf(const TrafficType& type) {
    return 0.5 * std::max(type.wingspanM, type.shape.lengthM);
}
// The fastest from which a stop atM ahead is met, a tick at a time.
double stopMps(double aheadM) {
    constexpr double kStepMps = kBrakeMps2 * kTrafficTickS;
    return std::sqrt(kStepMps * kStepMps + 2 * kBrakeMps2 * std::max(0.0, aheadM)) - kStepMps;
}

}  // namespace

// ---- bands --------------------------------------------------------------------------------------

namespace ground {

void Band::make(const GroundPath& path) {
    count = 0;
    for (int i = 0; i < path.count; ++i) {
        const GroundPath::Piece& p = path.pieces[static_cast<std::size_t>(i)];
        const double sweepRad = std::fabs(p.curve) * p.lenM;
        const int parts = std::max(1, static_cast<int>(std::ceil(sweepRad / degToRad(45))));
        const double sagM =
            p.curve == 0 ? 0.0 : (1 - std::cos(0.5 * sweepRad / parts)) / std::fabs(p.curve);
        for (int k = 0; k < parts && count < kMaxChords; ++k) {
            Chord& c = chords[static_cast<std::size_t>(count++)];
            c.startM = p.startM + p.lenM * k / parts;
            c.endM = p.startM + p.lenM * (k + 1) / parts;
            c.a = path.at(c.startM).at;
            c.b = path.at(c.endM).at;
            c.sagM = sagM;
        }
    }
    for (int first = 0; first < count; first += kGroup) {
        Box& box = boxes[static_cast<std::size_t>(first / kGroup)];
        box.low = {kFarM, kFarM};
        box.high = {-kFarM, -kFarM};
        for (int i = first; i < std::min(count, first + kGroup); ++i) {
            const Chord& c = chords[static_cast<std::size_t>(i)];
            box.low = {std::min({box.low.eM, c.a.eM - c.sagM, c.b.eM - c.sagM}),
                       std::min({box.low.nM, c.a.nM - c.sagM, c.b.nM - c.sagM})};
            box.high = {std::max({box.high.eM, c.a.eM + c.sagM, c.b.eM + c.sagM}),
                        std::max({box.high.nM, c.a.nM + c.sagM, c.b.nM + c.sagM})};
            box.endM = c.endM;
        }
    }
}

bool Band::reaches(const Pt2& low, const Pt2& high, double fromM, double nearM) const {
    for (int g = 0; g * kGroup < count; ++g) {
        const Box& b = boxes[static_cast<std::size_t>(g)];
        if (b.endM >= fromM && b.low.eM - nearM <= high.eM && b.high.eM + nearM >= low.eM &&
            b.low.nM - nearM <= high.nM && b.high.nM + nearM >= low.nM)
            return true;
    }
    return false;
}

bool Band::within(const Pt2& p, double fromM, double nearM) const {
    for (int g = 0; g * kGroup < count; ++g) {
        const Box& box = boxes[static_cast<std::size_t>(g)];
        if (box.endM < fromM || p.eM < box.low.eM - nearM || p.eM > box.high.eM + nearM ||
            p.nM < box.low.nM - nearM || p.nM > box.high.nM + nearM)
            continue;
        for (int i = g * kGroup; i < std::min(count, (g + 1) * kGroup); ++i) {
            const Chord& c = chords[static_cast<std::size_t>(i)];
            if (c.endM < fromM) continue;
            Pt2 a = c.a;
            if (c.startM < fromM && c.endM > c.startM) {
                const double t = (fromM - c.startM) / (c.endM - c.startM);
                a = {a.eM + t * (c.b.eM - a.eM), a.nM + t * (c.b.nM - a.nM)};
            }
            const double e = c.b.eM - a.eM, n = c.b.nM - a.nM, len2 = e * e + n * n;
            const double t =
                len2 > 0 ? std::clamp(((p.eM - a.eM) * e + (p.nM - a.nM) * n) / len2, 0.0, 1.0)
                         : 0.0;
            const double de = p.eM - a.eM - t * e, dn = p.nM - a.nM - t * n;
            const double reachM = nearM + c.sagM;
            if (de * de + dn * dn < reachM * reachM) return true;
        }
    }
    return false;
}

bool touches(const Way& y, double toM, const Way& x, double slackM) {
    const double nearM = y.radiusM + x.radiusM + kTouchM - slackM;
    const double endM = std::min(toM, y.path->lengthM);
    // The box around the stretch of y, to leave out most of the others at once.
    Pt2 low{kFarM, kFarM}, high{-kFarM, -kFarM};
    for (int i = 0; i < y.band->count; ++i) {
        const Band::Chord& c = y.band->chords[static_cast<std::size_t>(i)];
        if (c.endM < y.alongM) continue;
        if (c.startM > endM) break;
        low = {std::min({low.eM, c.a.eM - c.sagM, c.b.eM - c.sagM}),
               std::min({low.nM, c.a.nM - c.sagM, c.b.nM - c.sagM})};
        high = {std::max({high.eM, c.a.eM + c.sagM, c.b.eM + c.sagM}),
                std::max({high.nM, c.a.nM + c.sagM, c.b.nM + c.sagM})};
    }
    if (!x.band->reaches(low, high, x.alongM, nearM)) return false;
    for (double s = y.alongM;; s = std::min(s + kMustStepM, endM)) {
        if (x.band->within(y.path->at(s).at, x.alongM, nearM)) return true;
        if (s >= endM) return false;
    }
}

double conflictM(const Disc& d, double radiusM) {
    return radiusM + d.radiusM + kClearOfPlayerM;
}
double keepM(const Disc& d, double radiusM) {
    return std::max(conflictM(d, radiusM),
                    d.player ? kPlayerGapM : radiusM + d.radiusM + kGroundGapM);
}

void Discs::make(const world::LocalFrame& frame, const GroundView& view) {
    count = 0;
    const PlayerView* p = view.player;
    if (p && p->onGround) {
        const Pt2 at = frame.toLocal({p->latDeg, p->lonDeg});
        const double radiusM = std::max(kLeastPlayerM, 0.5 * p->wingspanM);
        const double mps = p->gsKt < 1 ? 0.0 : ktToMps(p->gsKt);
        for (int k = 0; k < (mps > 0 ? 4 : 1); ++k) {  // now and in 3, 6 and 9 s
            const double aheadM = 3 * k * mps;
            discs[static_cast<std::size_t>(count++)] = {
                {at.eM + aheadM * std::sin(p->trackTrueRad),
                 at.nM + aheadM * std::cos(p->trackTrueRad)},
                radiusM,
                true};
        }
    }
    for (int i = 0; i < view.obstacleCount && count < kMaxDiscs; ++i)
        discs[static_cast<std::size_t>(count++)] = {view.obstacles[i].at, view.obstacles[i].radiusM,
                                                    false};
}

const Disc* Discs::at(const Pt2& p, double radiusM) const {
    for (int i = 0; i < count; ++i) {
        const Disc& d = discs[static_cast<std::size_t>(i)];
        if (distM(p, d.at) < conflictM(d, radiusM)) return &d;
    }
    return nullptr;
}

}  // namespace ground

// ---- the line -----------------------------------------------------------------------------------

double GroundFlow::Impl::Mover::mustM() const {
    return std::max(pub.alongM + pub.mps * pub.mps / (2 * kBrakeMps2), pub.committedM) + 1;
}

int GroundFlow::Impl::slotOf(const Field& f, std::uint32_t id) const {
    for (int i = 0; i < f.lineCount; ++i)
        if (movers[static_cast<std::size_t>(f.line[static_cast<std::size_t>(i)])].pub.id == id)
            return f.line[static_cast<std::size_t>(i)];
    return -1;
}

void GroundFlow::Impl::insert(Field& f, int slot, int at) {
    for (int i = f.lineCount; i > at; --i)
        f.line[static_cast<std::size_t>(i)] = f.line[static_cast<std::size_t>(i - 1)];
    f.line[static_cast<std::size_t>(at)] = slot;
    ++f.lineCount;
    ++f.version;
}

void GroundFlow::Impl::remove(Field& f, int slot) {
    const auto end = f.line.begin() + f.lineCount;
    const auto at = std::find(f.line.begin(), end, slot);
    if (at == end) return;
    std::copy(at + 1, end, at);
    --f.lineCount;
    ++f.version;
}

bool GroundFlow::Impl::standsAt(const Field& f, const Way& way, double mustM, int at,
                                int skip) const {
    for (int i = 0, n = 0; i < f.lineCount; ++i) {
        const int slot = f.line[static_cast<std::size_t>(i)];
        if (slot == skip) continue;
        const Mover& m = movers[static_cast<std::size_t>(slot)];
        if (n++ < at ? ground::touches(way, mustM, m.way())
                     : ground::touches(m.way(), m.mustM(), way))
            return false;
    }
    return true;
}

int GroundFlow::Impl::placeFor(const Field& f, const Way& way, double mustM, int skip) const {
    // Before the first whose way it has to be able to cross.
    int at = 0;
    for (int i = 0; i < f.lineCount; ++i) {
        const int slot = f.line[static_cast<std::size_t>(i)];
        if (slot == skip) continue;
        if (ground::touches(way, mustM, movers[static_cast<std::size_t>(slot)].way())) break;
        ++at;
    }
    return standsAt(f, way, mustM, at, skip) ? at : -1;
}

void GroundFlow::Impl::lookAhead(const Field& f, int slot) {
    Mover& m = movers[static_cast<std::size_t>(slot)];
    const double s = m.pub.alongM, lengthM = m.path.lengthM;
    const double gapM = kGroundGapM - ground::kTouchM;
    const double lookM = m.pub.mps * m.pub.mps / (2 * kBrakeMps2) + gapM + kLookM;
    const double endM = std::min(lengthM, s + lookM);
    m.freeM = endM < lengthM ? endM : kFarM;
    m.blocker = 0;
    if (m.pushed) return;
    bool ahead = true;  // of it in the line
    std::array<std::pair<const Mover*, bool>, kMaxTraffic> others{};
    int count = 0;
    for (int i = 0; i < f.lineCount; ++i) {
        const int k = f.line[static_cast<std::size_t>(i)];
        if (k == slot)
            ahead = false;
        else
            others[static_cast<std::size_t>(count++)] = {&movers[static_cast<std::size_t>(k)],
                                                         ahead};
    }
    for (double at = s;; at = std::min(at + kGapStepM, endM)) {
        const Pt2 p = m.path.at(at).at;
        for (int i = 0; i < count; ++i) {
            const auto& [o, earlier] = others[static_cast<std::size_t>(i)];
            const double nearM = m.pub.radiusM + o->pub.radiusM + ground::kTouchM;
            // Behind it in the line there is nobody in its way, unless the line is broken.
            if (earlier ? !o->band.within(p, o->pub.alongM, nearM)
                        : distM(p, o->path.at(o->pub.alongM).at) >= nearM - kNetSlackM)
                continue;
            m.freeM = at - (earlier ? gapM : kNetStopM);
            m.blockedM = at;
            m.blocker = o->pub.id;
            return;
        }
        if (at >= endM) return;
    }
}

void GroundFlow::Impl::changePlaces(Field& f, double nowS) {
    const std::array<int, kMaxTraffic> order = f.line;
    for (int i = 0; i < f.lineCount; ++i) {
        const int ySlot = order[static_cast<std::size_t>(i)];
        const Mover& y = movers[static_cast<std::size_t>(ySlot)];
        const int xSlot = y.blocker ? slotOf(f, y.blocker) : -1;
        if (xSlot < 0 || y.seen != f.version) continue;
        const auto end = f.line.begin() + f.lineCount;
        const auto iy = std::find(f.line.begin(), end, ySlot);
        const auto ix = std::find(f.line.begin(), end, xSlot);
        if (ix > iy) continue;
        const Mover& x = movers[static_cast<std::size_t>(xSlot)];
        const bool never = x.pub.wait == GroundWait::Player || x.pub.wait == GroundWait::Obstacle ||
                           (x.pub.wait == GroundWait::Released && x.pub.standsS > kNotReleasedS);
        if (!never) {
            const Pt2 meet = y.path.at(y.blockedM).at;
            const double nearM = x.pub.radiusM + y.pub.radiusM + ground::kTouchM;
            double at = x.pub.alongM;
            while (at < x.path.lengthM && distM(x.path.at(at).at, meet) >= nearM) at += kGapStepM;
            const double yS = (y.blockedM - y.pub.alongM) / kPlaceMps;
            const double xS = (at - x.pub.alongM) / kPlaceMps;
            if (yS + kPlaceWorthS > xS) continue;
            if (std::any_of(f.swaps.begin(), f.swaps.end(), [&](const ground::Swap& s) {
                    return s.first == x.pub.id && s.second == y.pub.id &&
                           nowS - s.atS < kPlaceAgainS;
                }))
                continue;
        }
        if (std::any_of(ix, iy, [&](int z) {
                const Mover& m = movers[static_cast<std::size_t>(z)];
                return ground::touches(m.way(), m.mustM(), y.way());
            }))
            continue;
        std::rotate(ix, iy, iy + 1);
        f.swaps[static_cast<std::size_t>(f.changes++) % f.swaps.size()] = {y.pub.id, x.pub.id,
                                                                           nowS};
        ++f.version;
    }
}

// ---- driving ------------------------------------------------------------------------------------

void GroundFlow::Impl::updateHold(Mover& m) const {
    if (m.released < m.path.crossingCount)
        m.pub.holdM = m.path.crossings[static_cast<std::size_t>(m.released)].holdM;
    else if (m.kind == GroundKind::Departure && !m.holdReleased)
        m.pub.holdM = m.holdEndM;
    else
        m.pub.holdM = kFarM;
}

int GroundFlow::Impl::placeToGo(const Field& f, int slot, double toM) const {
    const Way way = movers[static_cast<std::size_t>(slot)].way();
    int at = 0;
    for (; f.line[static_cast<std::size_t>(at)] != slot; ++at) {
        const Mover& x = movers[static_cast<std::size_t>(f.line[static_cast<std::size_t>(at)])];
        if (ground::touches(way, toM, x.way())) return standsAt(f, way, toM, at, slot) ? at : -1;
    }
    return at;
}

// What it has been let to do it is committed to as soon as it can be: then it goes first where
// others can still stop short of its way, so that one that waited for its release is not passed
// over for ever.
void GroundFlow::Impl::commit(Field& f, int slot) {
    Mover& m = movers[static_cast<std::size_t>(slot)];
    if (m.pendingM <= m.pub.committedM) return;
    const double toM = std::max(m.pendingM + 1, m.mustM());
    const int at = placeToGo(f, slot, toM);
    if (at < 0) return;
    if (f.line[static_cast<std::size_t>(at)] != slot) {
        remove(f, slot);
        insert(f, slot, at);
        ++f.changes;
    }
    m.pub.committedM = m.pendingM;
}

void GroundFlow::Impl::drive(Field& f, int slot, const ground::Discs& discs) {
    Mover& m = movers[static_cast<std::size_t>(slot)];
    GroundMover& g = m.pub;
    if (m.pushed) {
        const bool clear = std::none_of(f.line.begin(), f.line.begin() + f.lineCount, [&](int k) {
            const Mover& z = movers[static_cast<std::size_t>(k)];
            return k != slot && ground::touches(z.way(), z.mustM(), m.way());
        });
        if (clear) {
            m.pushed = false;
            ++f.version;
        }
    }
    if (m.seen != f.version || (f.ticks + slot) % kLookEveryTicks == 0) {
        lookAhead(f, slot);
        m.seen = f.version;
    }
    commit(f, slot);

    const double s = g.alongM, v = g.mps, lengthM = m.path.lengthM;
    double stopM = kFarM;
    GroundWait why = GroundWait::None;
    const auto stopAt = [&](double atM, GroundWait reason) {
        if (atM >= stopM) return;
        stopM = atM;
        why = reason;
    };
    stopAt(g.holdM, GroundWait::Released);
    if (!m.pushed)
        stopAt(std::max({m.freeM, s + v * v / (2 * kBrakeMps2), g.committedM}),
               GroundWait::Traffic);

    // The player and the obstacles.
    const Pt2 here = m.path.at(s).at;
    const double headingRad = m.path.at(s).headingRad;
    for (int i = 0; i < discs.count; ++i) {
        const ground::Disc& d = discs.discs[static_cast<std::size_t>(i)];
        const double conflictM = ground::conflictM(d, g.radiusM);
        const double keepM = ground::keepM(d, g.radiusM);
        const double nowM = distM(here, d.at);
        if (nowM > kDiscLookM + keepM) continue;
        const bool behind = (d.at.eM - here.eM) * std::sin(headingRad) +
                                (d.at.nM - here.nM) * std::cos(headingRad) <
                            0;
        double keptFromM = -1;  // from here it is too near to stop at
        for (double at = s;; at = std::min(at + kDiscStepM, std::min(lengthM, s + kDiscLookM))) {
            const double apartM = distM(m.path.at(at).at, d.at);
            if (apartM >= keepM)
                keptFromM = -1;
            else if (keptFromM < 0)
                keptFromM = at;
            // One behind it that it is leaving is not in its way.
            if (apartM < conflictM && (!behind || apartM < nowM - 0.5)) {
                stopAt(std::max(s, keptFromM - kDiscStepM),
                       d.player ? GroundWait::Player : GroundWait::Obstacle);
                break;
            }
            if (at >= std::min(lengthM, s + kDiscLookM)) break;
        }
    }

    double mps = m.path.speedMps(s, stopM);
    mps = std::min(mps, stopMps(stopM - s));
    if (m.path.endMps <= 0) mps = std::min(mps, stopMps(lengthM - s));
    if (m.pushed) mps = std::min(mps, kPushMps);
    if (m.halted) mps = 0;
    mps = std::max(
        0.0, std::clamp(mps, v - kHardBrakeMps2 * kTrafficTickS, v + kAccelMps2 * kTrafficTickS));
    double alongM = std::min(lengthM, s + mps * kTrafficTickS);
    const double aimM = m.path.endMps <= 0 ? std::min(stopM, lengthM) : stopM;
    if (aimM >= alongM && aimM - alongM < kThereM && mps <= 1 &&
        std::fabs(wrapPi(m.path.at(aimM).headingRad - m.path.at(s).headingRad)) <= kThereTurnRad) {
        alongM = std::min(aimM, lengthM);
        mps = 0;
    }
    if (s >= lengthM) mps = 0;
    g.alongM = alongM;
    g.mps = mps;

    const bool stands = mps < ground::kStandsMps;
    g.standsS = stands ? g.standsS + kTrafficTickS : 0.0;
    g.wait = GroundWait::None;
    if (stands && alongM < lengthM) {
        if (m.halted)
            g.wait = GroundWait::Player;
        else if (why != GroundWait::Traffic || m.blocker != 0)
            g.wait = why;
    }
    g.waitsFor = g.wait == GroundWait::Traffic ? m.blocker : 0;

    if (m.spotHeld && m.kind == GroundKind::Departure) {
        const ParkingSpot& spot = f.parking.spot(g.spot);
        if (distM(m.path.at(alongM).at, spot.at) > g.radiusM + spot.radiusM) {
            f.parking.hold(g.spot, 0);
            m.spotHeld = false;
        }
    }
}

// ---- the public face ----------------------------------------------------------------------------

GroundFlow::GroundFlow() : impl_(std::make_unique<Impl>()) {}
GroundFlow::~GroundFlow() = default;

void GroundFlow::open(int field, const Airport& airport, const FieldRunways& runways,
                      const TrafficType* types, int typeCount, const TerrainQuery& terrain,
                      const world::Pt2* keepFree) {
    beginOpen(field, airport, runways, types, typeCount, terrain, keepFree);
    while (!openStep(field)) {
    }
}

void GroundFlow::beginOpen(int field, const Airport& airport, const FieldRunways& runways,
                           const TrafficType* types, int typeCount, const TerrainQuery& terrain,
                           const world::Pt2* keepFree) {
    close(field);
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    f.airport = &airport;
    f.hasKeepFree = keepFree != nullptr;
    if (keepFree) f.keepFree = *keepFree;
    f.runways = runways;
    f.frame = world::LocalFrame(airport.latDeg, airport.lonDeg);
    f.types = types;
    f.typeCount = typeCount;
    f.terrain = &terrain;
    f.stepsDone = 0;
}

bool GroundFlow::openStep(int field) {
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    if (f.open || !f.airport) return f.open;
    switch (f.stepsDone++) {
    case 0: f.graph.build(*f.airport, f.runways); return false;
    case 1:
        f.parking.build(*f.airport, f.runways, f.graph, f.types, f.typeCount,
                        f.hasKeepFree ? &f.keepFree : nullptr);
        return false;
    default: break;
    }
    f.parking.fill(*f.airport, f.types);
    impl_->openField(f);
    f.noseIn.fill(false);
    f.swaps.fill({});
    f.changes = 0;
    f.ticks = 0;
    f.stepsDone = 0;
    f.open = true;
    return true;
}

void GroundFlow::close(int field) {
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    for (int i = 0; i < f.lineCount; ++i)
        impl_->movers[static_cast<std::size_t>(f.line[static_cast<std::size_t>(i)])].pub = {};
    f.lineCount = 0;
    ++f.version;
    f.graph.clear();
    f.parking.clear();
    f.open = false;
    f.airport = nullptr;
    f.stepsDone = 0;
}

void GroundFlow::clear() {
    for (int i = 0; i < kMaxGroundFields; ++i) close(i);
    impl_->stillSinceS = -1;
    impl_->stillS = 0;
}

const TaxiGraph& GroundFlow::graph(int field) const {
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    return f.open ? f.graph : impl_->noGraph;
}
const Parking& GroundFlow::parking(int field) const {
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    return f.open ? f.parking : impl_->noParking;
}
Parking& GroundFlow::parking(int field) {
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    return f.open ? f.parking : impl_->noParking;
}

GroundFlow::Gates GroundFlow::gates(int field, int runway) const {
    const TaxiGraph& g = graph(field);
    Gates out;
    for (int i = 0; i < g.gateCount(); ++i) {
        if (g.gate(i).runway != runway) continue;
        if (out.count++ == 0) out.first = i;
    }
    return out;
}

bool GroundFlow::gateFits(int field, int gate, int typeIndex, GroundKind kind) const {
    return impl_->gateFits(impl_->fields[static_cast<std::size_t>(field)], gate, typeIndex, kind);
}

bool GroundFlow::planDeparture(int spot, int gate, int typeIndex, const GroundView& view, int field,
                               GroundPlan& out) {
    return impl_->departure(impl_->fields[static_cast<std::size_t>(field)], spot, gate, typeIndex,
                            view, out);
}

bool GroundFlow::findArrival(int field, int runway, int typeIndex, double alongM, double mps,
                             const GroundView& view, GroundPlan& out) {
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    return impl_->arrival(f, runway, typeIndex, alongM, mps, view, *this, out);
}

bool GroundFlow::fits(const GroundPlan& plan, const GroundView& view) const {
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(plan.field)];
    if (!f.open || (plan.spot >= 0 && f.parking.heldBy(plan.spot) != 0)) return false;
    impl_->trial.make(plan.path);
    const Way way{&plan.path, &impl_->trial, plan.startM, radiusOf(f.types[plan.typeIndex])};
    double committedM = plan.kind == GroundKind::Arrival ? plan.clearM : 0.0;
    for (int i = 0; i < plan.path.crossingCount; ++i) {
        const GroundPath::Crossing& c = plan.path.crossings[static_cast<std::size_t>(i)];
        if (c.holdM < plan.startM - 0.5) committedM = std::max(committedM, c.clearM);
    }
    const double mustM =
        std::max(plan.startM + plan.startMps * plan.startMps / (2 * kBrakeMps2), committedM) + 1;
    ground::Discs discs;
    discs.make(f.frame, view);
    const double endM = std::min(mustM, plan.path.lengthM);
    for (double s = plan.startM;; s = std::min(s + kMustStepM, endM)) {
        if (discs.at(plan.path.at(s).at, way.radiusM)) return false;
        if (s >= endM) break;
    }
    return impl_->placeFor(f, way, mustM, -1) >= 0;
}

void GroundFlow::start(int slot, std::uint32_t id, const GroundPlan& plan, double mps,
                       const GroundView&) {
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(plan.field)];
    Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    m.pub = {};
    m.pub.id = id;
    m.pub.field = plan.field;
    m.pub.typeIndex = plan.typeIndex;
    m.pub.radiusM = radiusOf(f.types[plan.typeIndex]);
    m.pub.alongM = plan.startM;
    m.pub.mps = mps;
    m.pub.spot = plan.spot;
    m.pub.holdRunways = plan.runways;
    m.path = plan.path;
    m.band.make(m.path);
    m.legs = plan.legs;
    m.legCount = plan.legCount;
    m.kind = plan.kind;
    m.gate = plan.gate;
    m.runway = plan.runway;
    m.holdEndM = plan.holdM;
    m.runwayAlongM = plan.runwayAlongM;
    m.released = 0;
    m.holdReleased = m.halted = m.pushed = m.spotHeld = false;
    m.pendingM = 0;
    m.pub.committedM = plan.kind == GroundKind::Arrival ? plan.clearM : 0.0;
    // Put further on: what is behind it is done with.
    for (int i = 0; i < m.path.crossingCount; ++i) {
        const GroundPath::Crossing& c = m.path.crossings[static_cast<std::size_t>(i)];
        if (c.holdM >= plan.startM - 0.5) break;
        m.released = i + 1;
        if (c.clearM > plan.startM) m.pub.committedM = std::max(m.pub.committedM, c.clearM);
    }
    m.freeM = plan.startM;
    m.blocker = 0;
    m.seen = 0;
    impl_->updateHold(m);
    if (plan.spot >= 0) {
        f.parking.hold(plan.spot, id);
        m.spotHeld = true;
        if (plan.kind == GroundKind::Departure)
            f.noseIn[static_cast<std::size_t>(plan.spot)] = false;
    }
    const int at = impl_->placeFor(f, m.way(), m.mustM(), slot);
    impl_->insert(f, slot, at < 0 ? f.lineCount : at);
}

void GroundFlow::stop(int slot) {
    Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    if (m.pub.id == 0) return;
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    if (m.kind == GroundKind::Arrival && m.pub.spot >= 0 && arrived(slot))
        f.noseIn[static_cast<std::size_t>(m.pub.spot)] = true;
    if (m.spotHeld) f.parking.hold(m.pub.spot, 0);
    m.spotHeld = false;
    impl_->remove(f, slot);
    m.pub = {};
}

void GroundFlow::tick(int field, const GroundView& view) {
    const PlayerView* p = view.player;
    if (p && p->onGround && p->gsKt < 1) {
        if (impl_->stillSinceS < 0) impl_->stillSinceS = view.nowS;
        impl_->stillS = view.nowS - impl_->stillSinceS;
    } else {
        impl_->stillSinceS = -1;
        impl_->stillS = 0;
    }
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    if (!f.open) return;
    if (++f.ticks % kPlacesEveryTicks == 0) impl_->changePlaces(f, view.nowS);
    ground::Discs discs;
    discs.make(f.frame, view);
    for (int i = 0; i < f.lineCount; ++i)
        impl_->drive(f, f.line[static_cast<std::size_t>(i)], discs);
}

const GroundMover& GroundFlow::mover(int slot) const {
    return impl_->movers[static_cast<std::size_t>(slot)].pub;
}
const GroundPath& GroundFlow::path(int slot) const {
    return impl_->movers[static_cast<std::size_t>(slot)].path;
}

TrafficPose GroundFlow::pose(int slot) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    TrafficPose p;
    if (m.pub.id == 0) return p;
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    const GroundPath::At at = m.path.at(m.pub.alongM);
    const LatLon where = f.frame.toLatLon(at.at);
    p.latDeg = where.latDeg;
    p.lonDeg = where.lonDeg;
    p.altMslFt = mToFt(f.terrain->elevationM(where.latDeg, where.lonDeg));
    p.headingTrueRad = p.trackTrueRad = static_cast<float>(wrap2Pi(at.headingRad));
    p.gsKt = static_cast<float>(mpsToKt(m.pub.mps));
    p.onGround = p.gearDown = true;
    return p;
}

bool GroundFlow::arrived(int slot) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    return m.pub.id != 0 && m.pub.alongM >= m.path.lengthM - 0.01;
}

int GroundFlow::nextCrossing(int slot) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    return m.pub.id != 0 && m.released < m.path.crossingCount ? m.released : -1;
}

void GroundFlow::release(int slot) {
    Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    if (m.pub.id == 0) return;
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    if (m.released < m.path.crossingCount) {
        m.pendingM = m.path.crossings[static_cast<std::size_t>(m.released++)].clearM;
    } else if (m.kind == GroundKind::Departure && !m.holdReleased) {
        m.holdReleased = true;
        m.pendingM = m.path.lengthM;
    } else {
        return;
    }
    impl_->updateHold(m);
    impl_->commit(f, slot);
    ++f.version;
}

bool GroundFlow::clearTo(int slot, double toM, const GroundView& view) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    if (m.pub.id == 0) return false;
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    ground::Discs discs;
    discs.make(f.frame, view);
    const double endM = std::min(toM + 1, m.path.lengthM);
    for (double s = m.pub.alongM;; s = std::min(s + kMustStepM, endM)) {
        if (discs.at(m.path.at(s).at, m.pub.radiusM)) return false;
        if (s >= endM) break;
    }
    return impl_->placeToGo(f, slot, endM) >= 0;
}

void GroundFlow::halt(int slot, bool on) {
    impl_->movers[static_cast<std::size_t>(slot)].halted = on;
}

double GroundFlow::secondsTo(int slot, double toM) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    return m.path.secondsTo(toM, m.pub.alongM, m.pub.mps);
}

bool GroundFlow::reroute(int slot, int runway, bool mayTurnRound, const GroundView& view,
                         bool (*gateOk)(const void* context, int gate), const void* context) {
    Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    if (m.pub.id == 0) return false;
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    if (!impl_->another(f, slot, runway, mayTurnRound, view, gateOk, context)) return false;
    const GroundPlan& plan = impl_->newPlan;

    // Its place in the line, when the new way allows that; else at the end.
    impl_->trial.make(plan.path);
    const Way way{&plan.path, &impl_->trial, plan.startM, m.pub.radiusM};
    const double mustM = plan.startM + m.pub.mps * m.pub.mps / (2 * kBrakeMps2) + 1;
    const auto end = f.line.begin() + f.lineCount;
    int at = static_cast<int>(std::find(f.line.begin(), end, slot) - f.line.begin());
    if (!impl_->standsAt(f, way, mustM, at, slot)) {
        at = f.lineCount - 1;
        if (!impl_->standsAt(f, way, mustM, at, slot)) return false;
    }
    impl_->remove(f, slot);

    if (m.spotHeld) f.parking.hold(m.pub.spot, 0);
    m.spotHeld = plan.spot >= 0;
    if (m.spotHeld) f.parking.hold(plan.spot, m.pub.id);
    m.pub.spot = plan.spot;
    m.pub.alongM = plan.startM;
    m.pub.committedM = 0;
    m.pub.holdRunways = plan.runways;
    m.pub.wait = GroundWait::None;
    m.pub.waitsFor = 0;
    m.pub.standsS = 0;
    m.path = plan.path;
    m.band.make(m.path);
    m.legs = plan.legs;
    m.legCount = plan.legCount;
    m.kind = plan.kind;
    m.gate = plan.gate;
    m.runway = plan.runway;
    m.holdEndM = plan.holdM;
    m.runwayAlongM = plan.runwayAlongM;
    m.released = 0;
    m.holdReleased = false;
    m.pendingM = 0;
    m.freeM = plan.startM;
    m.blocker = 0;
    impl_->updateHold(m);
    impl_->insert(f, slot, at);
    return true;
}

GroundKind GroundFlow::kind(int slot) const {
    return impl_->movers[static_cast<std::size_t>(slot)].kind;
}

double GroundFlow::playerStillS() const {
    return impl_->stillS;
}

bool GroundFlow::facesPlayer(int slot, const GroundView& view) const {
    const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    const PlayerView* p = view.player;
    if (m.pub.id == 0 || !p || !p->onGround || m.pub.wait != GroundWait::Player) return false;
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    const GroundPath::At at = m.path.at(m.pub.alongM);
    const Pt2 to = f.frame.toLocal({p->latDeg, p->lonDeg});
    const double offRad = wrapPi(std::atan2(to.eM - at.at.eM, to.nM - at.at.nM) - at.headingRad);
    return std::fabs(offRad) < degToRad(60) && distM(to, at.at) < kDiscLookM;
}

int GroundFlow::ring(int field) const {
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    const auto waits = [](const GroundMover& m) {
        return m.wait == GroundWait::Traffic && m.standsS > kRingS;
    };
    for (int i = 0; i < f.lineCount; ++i) {
        const int slot = f.line[static_cast<std::size_t>(i)];
        int at = slot;
        for (int k = 0; k < f.lineCount && at >= 0; ++k) {
            const GroundMover& m = mover(at);
            if (!waits(m)) break;
            at = impl_->slotOf(f, m.waitsFor);
            if (at == slot) return slot;
        }
    }
    return -1;
}

void GroundFlow::pushOn(int slot) {
    Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
    if (m.pub.id == 0) return;
    Impl::Field& f = impl_->fields[static_cast<std::size_t>(m.pub.field)];
    m.pushed = true;
    impl_->remove(f, slot);
    impl_->insert(f, slot, 0);
}

int GroundFlow::placeChanges(int field) const {
    return impl_->fields[static_cast<std::size_t>(field)].changes;
}

const char* GroundFlow::check() const {
    for (int i = 0; i < kMaxGroundFields; ++i) {
        const Impl::Field& f = impl_->fields[static_cast<std::size_t>(i)];
        std::array<bool, kMaxTraffic> listed{};
        for (int k = 0; k < f.lineCount; ++k) {
            const int slot = f.line[static_cast<std::size_t>(k)];
            const Impl::Mover& m = impl_->movers[static_cast<std::size_t>(slot)];
            if (m.pub.id == 0 || m.pub.field != i) return "the line has one that is not there";
            if (listed[static_cast<std::size_t>(slot)]) return "one stands in the line twice";
            listed[static_cast<std::size_t>(slot)] = true;
            if (m.pub.mps < 0 || m.pub.alongM < 0 || m.pub.alongM > m.path.lengthM + 1e-6)
                return "a mover is off its way";
            if (!m.pushed && m.pub.alongM > m.pub.holdM + 0.5) return "one is past its hold point";
            if (m.spotHeld && f.parking.heldBy(m.pub.spot) != m.pub.id)
                return "a mover's spot is not held for it";
            for (int j = 0; j < k; ++j) {
                const Impl::Mover& x =
                    impl_->movers[static_cast<std::size_t>(f.line[static_cast<std::size_t>(j)])];
                if (!m.pushed && !x.pushed &&
                    ground::touches(m.way(), m.mustM(), x.way(), kNetSlackM))
                    return "a later one stands in the way of an earlier one";
            }
        }
        for (int slot = 0; slot < kMaxTraffic; ++slot) {
            const GroundMover& m = mover(slot);
            if (m.id != 0 && m.field == i && !listed[static_cast<std::size_t>(slot)])
                return "a mover is not in the line";
        }
    }
    return nullptr;
}

}  // namespace fsim::traffic

// Which runway ends an airport's taxiways serve, and what AirportFlow asks about them.

#include "traffic/AirportGround.h"

#include <algorithm>
#include <cmath>

#include "core/Units.h"

namespace fsim::traffic {
namespace {

constexpr int kGatePlans = 2;        // planned for one departure, at most (70 to 290 us each)
constexpr int kMaxTypes = 32;        // bits of a runway end's mask
constexpr double kStillFinalNm = 3;  // the approach a nominal landing is worked out from
constexpr double kLineUpKt = 8;      // as GroundPlan's way ends
constexpr double kBrakeMps2 = 2;     // on the runway
constexpr double kCornerMps2 = 0.6;  // sideways in the turn off
constexpr double kOffMps = 5;        // from the turn off to clear of the runway
constexpr double kClearBesideM = 5;  // of the wingtip beside the pavement, then
constexpr double kRollStepS = 0.5;   // of the look for where the roll is slow enough
constexpr std::uint32_t kHeightTicks = 20;  // between looks at the ground under the parked
constexpr double kHeightFt = 0.33;          // moved by more than 0.1 m: publish again

}  // namespace

AirportGround::AirportGround()
    : flow_(std::make_unique<GroundFlow>()), plan_(std::make_unique<GroundPlan>()),
      approach_(std::make_unique<AirPath>()) {}

void AirportGround::clear() {
    flow_->clear();
    for (Field& f : fields_) f = Field{};
    hasStart_ = false;
}

void AirportGround::reset(TrafficSystem& traffic, const PlayerView& start) {
    clear();
    for (int i = 0; i < kMaxGroundFields; ++i) traffic.setParked(i, nullptr, 0);
    hasStart_ = start.onGround;
    start_ = {start.latDeg, start.lonDeg};
}

void AirportGround::open(int field, const Airport& airport, const FieldRunways& runways,
                         const TrafficSystem& traffic, const TerrainQuery& terrain,
                         const TrafficWind& wind, bool atOnce) {
    Field& f = field_(field);
    f = Field{};
    if (airport.taxiways.empty() || traffic.typeCount() == 0) return;
    f.state = State::Opening;
    f.runways = &runways;
    f.terrain = &terrain;
    f.wind = wind;
    types_ = &traffic.type(0);
    world::Pt2 keep;
    if (hasStart_) keep = world::LocalFrame(airport.latDeg, airport.lonDeg).toLocal(start_);
    flow_->beginOpen(field, airport, runways, types_, std::min(traffic.typeCount(), kMaxTypes),
                     terrain, hasStart_ ? &keep : nullptr);
    while (atOnce && opening(field)) step(traffic);
}

void AirportGround::close(int field, TrafficSystem& traffic) {
    flow_->close(field);
    field_(field) = Field{};
    traffic.setParked(field, nullptr, 0);
}

void AirportGround::step(const TrafficSystem& traffic) {
    for (int i = 0; i < kMaxGroundFields; ++i) {
        Field& f = field_(i);
        if (f.state != State::Opening) continue;
        if (f.end < 0) {
            if (flow_->openStep(i)) f.end = 0;
            return;
        }
        if (f.end < f.runways->count()) {  // one runway end a step
            f.types[static_cast<std::size_t>(f.end)] = endTypes(i, f.end, traffic);
            ++f.end;
        }
        if (f.end >= f.runways->count()) {
            f.state = State::Ready;
            f.dirty = true;
        }
        return;
    }
}

FlowSite AirportGround::site(int field, int runway, const TrafficType& type,
                             const TrafficWind& wind) const {
    const Field& f = field_(field);
    return {f.runways, runway, &type, f.terrain, wind};
}

std::uint32_t AirportGround::endTypes(int field, int runway, const TrafficSystem& traffic) {
    const Runway& r = field_(field).runways->airport()->runways[static_cast<std::size_t>(runway)];
    const GroundFlow::Gates gates = flow_->gates(field, runway);
    std::uint32_t bits = 0;
    for (int t = 0; gates.count > 0 && t < std::min(traffic.typeCount(), kMaxTypes); ++t) {
        const TrafficType& type = traffic.type(t);
        if (r.lengthFt < type.minRunwayFt || (type.hardRunwayOnly && !r.hard)) continue;
        bool goes = false;
        for (int g = gates.first; g < gates.first + gates.count && !goes; ++g)
            goes = flow_->gateFits(field, g, t, GroundKind::Departure) && takesOff(field, g, t);
        if (!goes) continue;
        // Where it would be down and slow enough in still air.
        const FlowSite still = site(field, runway, type, {});
        SurfaceMove roll;
        if (finalPath(still, kStillFinalNm, 0, *approach_) &&
            landingMove(still, approach_->path.sample(approach_->path.lengthM()), roll) &&
            exitS(field, runway, t, roll) >= 0)
            bits |= 1u << t;
    }
    return bits;
}

bool AirportGround::networked(int field) const {
    const Field& f = field_(field);
    return std::any_of(f.types.begin(), f.types.end(), [](std::uint32_t t) { return t != 0; });
}

bool AirportGround::takesOff(int field, int gate, int type) const {
    const int runway = flow_->graph(field).gate(gate).runway;
    SurfaceMove roll;
    return takeoffMove(site(field, runway, types_[type], field_(field).wind),
                       flow_->lineUpM(field, gate, type), ktToMps(kLineUpKt), roll);
}

bool AirportGround::planDeparture(int field, int runway, int spot, int type,
                                  const GroundView& view) {
    const GroundFlow::Gates gates = flow_->gates(field, runway);
    int tries = 0;
    for (int g = gates.first; g < gates.first + gates.count && tries < kGatePlans; ++g) {
        if (!flow_->gateFits(field, g, type, GroundKind::Departure) || !takesOff(field, g, type))
            continue;
        if (flow_->planDeparture(spot, g, type, view, field, *plan_)) return true;
        ++tries;
    }
    return false;
}

double AirportGround::exitS(int field, int runway, int type, const SurfaceMove& roll) const {
    double t = roll.touchdownS;
    while (t < roll.durationS && roll.at(t).vMps > ktToMps(kExitKt)) t += kRollStepS;
    const SurfaceMove::At slow = roll.at(t);
    const double mps = std::max(1.0, slow.vMps);
    const TrafficType& tt = types_[type];
    const double turnM = std::max(15.0, 0.5 * tt.wingspanM);
    const double cornerMps = std::min(mps, std::sqrt(kCornerMps2 * turnM));
    const double brakeM = (mps * mps - cornerMps * cornerMps) / (2 * kBrakeMps2);
    const GroundFlow::Gates gates = flow_->gates(field, runway);
    for (int i = gates.first; i < gates.first + gates.count; ++i) {
        const RunwayGate& g = flow_->graph(field).gate(i);
        const double toM = g.alongM - slow.xM;
        if (toM < std::max(1.0, brakeM) || !flow_->gateFits(field, i, type, GroundKind::Arrival))
            continue;
        const double sideM = (*field_(field).runways)[runway].halfWidthM +
                             0.5 * std::max(tt.wingspanM, tt.shape.lengthM) + kClearBesideM;
        return t + (toM - brakeM) / mps + (mps - cornerMps) / kBrakeMps2 +
               sideM / std::max(0.5, std::sin(g.turnRad)) / kOffMps;
    }
    return -1;
}

TrafficPose AirportGround::spotPose(int field, int spot) const {
    const Field& f = field_(field);
    return parkedPose(flow_->parking(field).spot(spot), *f.runways, *f.terrain);
}

TrafficPose AirportGround::planPose(const GroundPlan& plan) const {
    const Field& f = field_(plan.field);
    const Airport& a = *f.runways->airport();
    const GroundPath::At at = plan.path.at(plan.startM);
    const LatLon where = world::LocalFrame(a.latDeg, a.lonDeg).toLatLon(at.at);
    TrafficPose p;
    p.latDeg = where.latDeg;
    p.lonDeg = where.lonDeg;
    p.altMslFt = mToFt(f.terrain->elevationM(where.latDeg, where.lonDeg));
    p.headingTrueRad = p.trackTrueRad = static_cast<float>(wrap2Pi(at.headingRad));
    p.onGround = p.gearDown = true;
    return p;
}

void AirportGround::publishField(int field, TrafficSystem& traffic) {
    Field& f = field_(field);
    const Parking& parking = flow_->parking(field);
    std::array<ParkedAircraft, kMaxParked> all{};
    int n = 0;
    for (int i = 0; i < parking.spotCount() && n < kMaxParked; ++i) {
        if (parking.parkedType(i) < 0) continue;
        ParkedAircraft& a = all[static_cast<std::size_t>(n)];
        a = {parking.parkedType(i), spotPose(field, i), i};
        f.altFt[static_cast<std::size_t>(n++)] = {i, static_cast<float>(a.pose.altMslFt)};
    }
    f.published = n;
    f.dirty = false;
    traffic.setParked(field, all.data(), n);
}

void AirportGround::publish(TrafficSystem& traffic, std::uint32_t ticks) {
    if (ticks % kHeightTicks == 0) {  // one field's ground at a time: tiles may have come in
        const int i = static_cast<int>(ticks / kHeightTicks % kMaxGroundFields);
        Field& f = field_(i);
        for (int k = 0; k < f.published && !f.dirty; ++k) {
            const auto [spot, altFt] = f.altFt[static_cast<std::size_t>(k)];
            f.dirty = std::fabs(spotPose(i, spot).altMslFt - altFt) > kHeightFt;
        }
    }
    for (int i = 0; i < kMaxGroundFields; ++i)
        if (field_(i).dirty) publishField(i, traffic);
}

}  // namespace fsim::traffic

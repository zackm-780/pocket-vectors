#include "traffic/AirportFlow.h"

#include <numeric>

namespace fsim::traffic {

struct AirportFlow::Impl {
    std::array<FlowAircraft, kMaxTraffic> aircraft{};
    std::array<FlowField, kMaxFlowFields> fields{};
    std::array<RunwayBook, kMaxFlowFields> books{};
    FlowTotals totals;
};

const char* flowPhaseName(FlowPhase phase) {
    static constexpr const char* kNames[] = {"approach",   "landing",   "vacating", "stopped",
                                             "hold short", "lining up", "rolling",  "outbound"};
    return kNames[static_cast<int>(phase)];
}

unsigned FlowTotals::goAroundCount() const {
    return std::accumulate(goArounds.begin(), goArounds.end(), 0u);
}

AirportFlow::AirportFlow() : impl_(std::make_unique<Impl>()) {}
AirportFlow::~AirportFlow() = default;

void AirportFlow::configure(TrafficDensity, const FlowConditions&, const FlowRequest*,
                            const NavDatabase&, const TerrainQuery&) {}
void AirportFlow::reset(TrafficSystem&, const FlowInputs&, std::uint32_t) {}
void AirportFlow::tick(TrafficSystem&, const FlowInputs&) {}

const FlowAircraft& AirportFlow::aircraft(int slot) const {
    return impl_->aircraft[static_cast<std::size_t>(slot)];
}
const FlowAircraft* AirportFlow::find(std::uint32_t id) const {
    for (const FlowAircraft& a : impl_->aircraft)
        if (id != 0 && a.id == id) return &a;
    return nullptr;
}
const FlowField& AirportFlow::field(int i) const {
    return impl_->fields[static_cast<std::size_t>(i)];
}
const RunwayBook& AirportFlow::book(int field) const {
    return impl_->books[static_cast<std::size_t>(field)];
}
const FlowTotals& AirportFlow::totals() const {
    return impl_->totals;
}
const char* AirportFlow::check(const TrafficSystem&) const {
    return nullptr;
}

}  // namespace fsim::traffic

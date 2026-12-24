#pragma once
// A6: the ground side of AirportFlow, private to it: the taxiway networks of its airports
// (GroundFlow), which runway ends they serve, the ways asked of them and the parked aircraft as the
// others see them. An airport without taxiways is never opened. Fields are AirportFlow's, by the
// same index. Nothing is allocated after the constructor.

#include <array>
#include <cstdint>
#include <memory>

#include "traffic/FlowPaths.h"
#include "traffic/GroundFlow.h"
#include "traffic/TrafficSystem.h"

namespace fsim::traffic {

constexpr double kExitKt = 40;  // a landing roll this slow can turn off
constexpr int kMaskTypes = 32;  // bits of a runway end's mask

class AirportGround {
public:
    AirportGround();

    GroundFlow& flow() { return *flow_; }
    const GroundFlow& flow() const { return *flow_; }
    GroundPlan& plan() { return *plan_; }  // the last one asked for

    void clear();  // forgets every field and the player's start
    // At a reset: clear(), nobody parked, and where the player is on the ground is kept free on the
    // aprons for the whole flight.
    void reset(TrafficSystem& traffic, const PlayerView& start);
    // runways and terrain must outlive the field. atOnce: at a reset, else in steps of step().
    void open(int field, const Airport& airport, const FieldRunways& runways,
              const TrafficSystem& traffic, const TerrainQuery& terrain, const TrafficWind& wind,
              bool atOnce);
    void close(int field, TrafficSystem& traffic);
    void step(const TrafficSystem& traffic);  // one step of opening one field
    bool opening(int field) const { return field_(field).state == State::Opening; }
    bool ready(int field) const { return field_(field).state == State::Ready; }

    // The types (bits) that can both leave this runway end and get off it by taxiway. 0: the end is
    // not served, and traffic uses it as without taxiways.
    std::uint32_t types(int field, int runway) const {
        return field_(field).types[static_cast<std::size_t>(runway)];
    }
    bool served(int field, int runway) const { return types(field, runway) != 0; }
    bool canUse(int field, int runway, int type) const {
        return type < kMaskTypes && (types(field, runway) >> type & 1u) != 0;
    }
    bool networked(int field) const;  // any end is served

    // Whether one that comes onto the runway by this gate can take off from there.
    bool takesOff(int field, int gate, int type) const;
    // From a spot by the first gate of the runway that has a way, into plan().
    bool planDeparture(int field, int runway, int spot, int type, const GroundView& view);
    // How long after a landing roll began it is off the runway by the first exit it can make,
    // estimated without planning a way; -1: there is none.
    double exitS(int field, int runway, int type, const SurfaceMove& roll) const;

    TrafficPose spotPose(int field, int spot) const;  // of one that stands there
    TrafficPose planPose(const GroundPlan& plan) const;
    void changed(int field) { field_(field).dirty = true; }  // who is parked there
    // Once a tick, after everything: hands what has changed to the traffic.
    void publish(TrafficSystem& traffic, std::uint32_t ticks);

private:
    enum class State : std::uint8_t { Closed, Opening, Ready };
    struct Field {
        State state = State::Closed;
        const FieldRunways* runways = nullptr;
        const TerrainQuery* terrain = nullptr;
        TrafficWind wind;
        int end = -1;  // opening: the runway end to look at next, -1: the network is being built
        std::array<std::uint32_t, kMaxRunwayEnds> types{};
        bool dirty = false;
        int published = 0;
        std::array<std::pair<int, float>, kMaxParked> altFt{};  // spot and height of each
    };

    Field& field_(int i) { return fields_[static_cast<std::size_t>(i)]; }
    const Field& field_(int i) const { return fields_[static_cast<std::size_t>(i)]; }
    FlowSite site(int field, int runway, const TrafficType& type, const TrafficWind& wind) const;
    std::uint32_t endTypes(int field, int runway, const TrafficSystem& traffic);
    void publishField(int field, TrafficSystem& traffic);

    std::unique_ptr<GroundFlow> flow_;
    std::unique_ptr<GroundPlan> plan_;
    std::unique_ptr<AirPath> approach_;  // scratch of endTypes
    const TrafficType* types_ = nullptr;
    std::array<Field, kMaxGroundFields> fields_{};
    bool hasStart_ = false;
    LatLon start_;
};

}  // namespace fsim::traffic

#pragma once
// A6: small made-up airports for the ground movement tests. East/north metres here are the taxi
// graph's own frame.

#include <doctest/doctest.h>

#include <memory>

#include "traffic/TaxiGraph.h"
#include "world/SyntheticAirport.h"

namespace fsim::traffic::test {

constexpr double kTaxiRunwayM = 1500;       // 09 starts at (0, 0), 27 at (this, 0)
constexpr double kTaxiStripM = 22.86 + 15;  // from the centerline to the strip's edge

// XTAX: one 150 ft wide runway 09/27 and nothing else yet.
inline testing::AirportBuilder taxiBuilder() {
    testing::AirportBuilder b("XTAX", 45.0, -122.0, 100.0f, AirportType::Small);
    b.runway("09", "27", {0, 0}, {kTaxiRunwayM, 0}, 30, 30);
    return b;
}

// A parallel taxiway 150 m north, entries at 0, 550 and 1,500 m that stop 12 m short of the
// centerline, a taxilane spur at 750 m and an apron that begins 44 m beyond its end.
inline Airport smallTaxiField() {
    testing::AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 150}, {550, 150}}, 15);
    b.taxiway({{550, 150}, {750, 150}}, 15);
    b.taxiway({{750, 150}, {1500, 150}}, 15);
    for (const double e : {0.0, 550.0, 1500.0}) b.taxiway({{e, 150}, {e, 12}}, 15);
    b.taxiway({{750, 150}, {750, 250}}, 8, TaxiwayKind::Taxilane);
    b.apron({{650, 294}, {850, 294}, {850, 400}, {650, 400}});
    return b.airport;
}

struct TaxiField {
    Airport airport;
    FieldRunways runways;
    std::unique_ptr<TaxiGraph> graph = std::make_unique<TaxiGraph>();

    explicit TaxiField(const Airport& a) : airport(a) {
        runways.build(airport);
        graph->build(airport, runways);
    }
    // The place on the ordinary network at (east, north), which has to be on it (within 1 m).
    TaxiPlace place(double eM, double nM) const {
        TaxiPlace p;
        double distM = 0;
        REQUIRE(graph->nearest({eM, nM}, 1.0, p, distM));
        return p;
    }
};

}  // namespace fsim::traffic::test

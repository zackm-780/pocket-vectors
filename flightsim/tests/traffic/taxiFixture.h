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

// Like KOTH: a parallel taxiway, three spurs that stop at the edge of an apron, and a second apron
// behind a taxilane along its front.
inline Airport kothLikeField() {
    testing::AirportBuilder b("XKOT", 45.0, -122.0, 100.0f, AirportType::Medium);
    b.runway("09", "27", {0, 0}, {2000, 0}, 30, 30);
    b.taxiway({{0, 150}, {600, 150}}, 15);
    b.taxiway({{600, 150}, {700, 150}}, 15);
    b.taxiway({{700, 150}, {800, 150}}, 15);
    b.taxiway({{800, 150}, {1400, 150}}, 15);
    b.taxiway({{1400, 150}, {2000, 150}}, 15);
    for (const double e : {0.0, 2000.0}) b.taxiway({{e, 150}, {e, 12}}, 15);
    for (const double e : {600.0, 700.0, 800.0}) b.taxiway({{e, 150}, {e, 250}}, 12);
    b.apron({{520, 250}, {880, 250}, {880, 420}, {520, 420}});
    b.taxiway({{1400, 150}, {1400, 240}, {1700, 240}}, 8, TaxiwayKind::Taxilane);
    b.apron({{1450, 250}, {1700, 250}, {1700, 320}, {1450, 320}});
    return b.airport;
}

// A strip no jet can use: a taxiway with an apron behind it, into which a stand's taxilane ends,
// and one between it and the runway.
inline Airport jetlessField() {
    testing::AirportBuilder b("XSTP", 45.0, -122.0, 100.0f, AirportType::Small);
    b.runway("09", "27", {0, 0}, {800, 0}, 30, 30, 60.0);
    b.taxiway({{0, 100}, {300, 100}}, 8);
    b.taxiway({{300, 100}, {600, 100}}, 8);
    b.taxiway({{0, 100}, {0, 8}}, 8);
    b.taxiway({{300, 100}, {300, 145}}, 8, TaxiwayKind::Taxilane);
    b.apron({{200, 110}, {420, 110}, {420, 200}, {200, 200}});
    b.apron({{440, 30}, {560, 30}, {560, 92}, {440, 92}});
    return b.airport;
}

// Four stands 48 m apart: taxilanes of 80 m from a taxiway into an apron.
constexpr int kStandCount = 4;
constexpr double kStandApartM = 48, kStandEastM = 600;
inline Airport standsField() {
    testing::AirportBuilder b("XSTD", 45.0, -122.0, 100.0f, AirportType::Medium);
    b.runway("09", "27", {0, 0}, {2000, 0}, 30, 30);
    b.taxiway({{0, 150}, {kStandEastM, 150}}, 23);
    b.taxiway({{0, 150}, {0, 12}}, 23);
    for (int i = 0; i < kStandCount; ++i) {
        const double e = kStandEastM + i * kStandApartM;
        if (i > 0) b.taxiway({{e - kStandApartM, 150}, {e, 150}}, 23);
        b.taxiway({{e, 150}, {e, 230}}, 8, TaxiwayKind::Taxilane);
    }
    const double lastM = kStandEastM + (kStandCount - 1) * kStandApartM;
    b.taxiway({{lastM, 150}, {lastM + 100, 150}}, 23);
    b.apron({{570, 190}, {780, 190}, {780, 260}, {570, 260}});
    return b.airport;
}

// An L-shaped apron around a corner of two taxiways; the notch is not apron.
inline Airport concaveField() {
    testing::AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 150}, {400, 150}, {900, 150}}, 15);
    b.taxiway({{0, 150}, {0, 12}}, 15);
    b.taxiway({{400, 150}, {400, 450}}, 15);
    b.apron({{420, 170}, {800, 170}, {800, 250}, {500, 250}, {500, 430}, {420, 430}});
    return b.airport;
}

// A large airport with long aprons beside its parallel taxiway, on which heavy ones can taxi.
inline Airport heavyField() {
    testing::AirportBuilder b("XHVY", 45.0, -122.0, 100.0f, AirportType::Large);
    b.runway("09", "27", {0, 0}, {3200, 0}, 30, 30);
    b.taxiway({{0, 300}, {1550, 300}}, 23);
    b.taxiway({{1550, 300}, {3200, 300}}, 23);
    for (const double e : {0.0, 1550.0, 3200.0}) b.taxiway({{e, 300}, {e, 12}}, 23);
    b.apron({{200, 340}, {1500, 340}, {1500, 470}, {200, 470}});
    b.apron({{1600, 325}, {2900, 325}, {2900, 400}, {1600, 400}});
    b.apron({{200, 200}, {1500, 200}, {1500, 275}, {200, 275}});
    return b.airport;
}

// A parallel taxiway and one single connector from it to the apron, entries at both ends.
inline Airport oneWayInField() {
    testing::AirportBuilder b("XONE", 45.0, -122.0, 100.0f, AirportType::Medium);
    b.runway("09", "27", {0, 0}, {2000, 0}, 30, 30);
    b.taxiway({{0, 150}, {1000, 150}}, 23);
    b.taxiway({{1000, 150}, {2000, 150}}, 23);
    for (const double e : {0.0, 2000.0}) b.taxiway({{e, 150}, {e, 12}}, 23);
    b.taxiway({{1000, 150}, {1000, 270}}, 23);
    b.taxiway({{1000, 270}, {800, 270}}, 12, TaxiwayKind::Taxilane);
    b.taxiway({{1000, 270}, {1200, 270}}, 12, TaxiwayKind::Taxilane);
    b.apron({{780, 290}, {1220, 290}, {1220, 420}, {780, 420}});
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

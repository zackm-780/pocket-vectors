// A6: parking spots and who stands on them, on made-up airports. The last test reads a real data
// pack and prints what it finds (local only, never in CI):
//   FSIM_PACK=<dir> ./flightsim_tests -tc="parking: the real pack" -ns

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "core/FlatTerrain.h"
#include "core/Units.h"
#include "nav/NavDb.h"
#include "traffic/Parking.h"
#include "traffic/allocCounter.h"
#include "traffic/taxiFixture.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;
using fsim::testing::AirportBuilder;
using world::Pt2;

namespace {

double distM(const Pt2& a, const Pt2& b) {
    return std::hypot(a.eM - b.eM, a.nM - b.nM);
}
double segM(const Pt2& p, const Pt2& a, const Pt2& b) {
    const Pt2 ab{b.eM - a.eM, b.nM - a.nM};
    const double len2 = ab.eM * ab.eM + ab.nM * ab.nM;
    double t = len2 > 0 ? ((p.eM - a.eM) * ab.eM + (p.nM - a.nM) * ab.nM) / len2 : 0;
    t = std::clamp(t, 0.0, 1.0);
    return distM(p, {a.eM + t * ab.eM, a.nM + t * ab.nM});
}

// Whether there is a way wide enough from a spot's joint to a gate and back from it.
bool taxis(const TaxiGraph& graph, const TaxiPlace& joint, const RunwayGate& gate, double halfSpanM,
           TaxiSearch& search) {
    auto route = std::make_unique<TaxiRoute>();
    search.from(graph, joint, 0, halfSpanM);
    if (!search.route(gate.place, gate.toward, *route)) return false;
    search.from(graph, gate.place, -gate.toward, halfSpanM);
    return search.route(joint, 0, *route);
}

// Of the runway ends with a gate that turns 80 to 100 degrees, how many some reachable spot of a
// size taxis to and from by such a gate. ends: how many have one.
int endsServed(const TaxiGraph& graph, const Parking& parking, SpotSize size, double halfSpanM,
               int& ends) {
    auto search = std::make_unique<TaxiSearch>();
    std::vector<int> all, served;
    const auto has = [](const std::vector<int>& v, int x) {
        return std::find(v.begin(), v.end(), x) != v.end();
    };
    for (int g = 0; g < graph.gateCount(); ++g) {
        const RunwayGate& gate = graph.gate(g);
        const double turnDeg = gate.turnRad / kRadPerDeg;
        if (turnDeg < 80 || turnDeg > 100) continue;
        if (!has(all, gate.runway)) all.push_back(gate.runway);
        for (int i = 0; i < parking.spotCount() && !has(served, gate.runway); ++i) {
            const ParkingSpot& s = parking.spot(i);
            if (s.size == size && s.reachable && taxis(graph, s.joint, gate, halfSpanM, *search))
                served.push_back(gate.runway);
        }
    }
    ends = static_cast<int>(all.size());
    return static_cast<int>(served.size());
}

struct ParkedField : TaxiField {
    std::unique_ptr<Parking> parking = std::make_unique<Parking>();

    explicit ParkedField(const Airport& a, const Pt2* keepFree = nullptr) : TaxiField(a) {
        build(keepFree);
    }
    void build(const Pt2* keepFree = nullptr) {
        const std::vector<TrafficType>& types = shippedTypes();
        parking->build(airport, runways, *graph, types.data(), static_cast<int>(types.size()),
                       keepFree);
    }
    void fill() { parking->fill(airport, shippedTypes().data()); }
    int count(SpotSize size) const {
        int n = 0;
        for (int i = 0; i < parking->spotCount(); ++i) n += parking->spot(i).size == size;
        return n;
    }
    int reachable(SpotSize size) const {
        int n = 0;
        for (int i = 0; i < parking->spotCount(); ++i)
            n += parking->spot(i).size == size && parking->spot(i).reachable;
        return n;
    }
    int parkedOf(SpotSize size, bool onlyReachable = false) const {
        int n = 0;
        for (int i = 0; i < parking->spotCount(); ++i)
            n += parking->spot(i).size == size && parking->parkedType(i) >= 0 &&
                 (parking->spot(i).reachable || !onlyReachable);
        return n;
    }
    int stands() const {
        int n = 0;
        for (int i = 0; i < parking->spotCount(); ++i) n += parking->spot(i).stand;
        return n;
    }
};

// ---- the checker: brute force over all rings and links, from the airport's own data --------------

struct Ground {
    std::vector<std::vector<Pt2>> rings;
    std::vector<std::array<Pt2, 2>> runways;  // the pavement's two ends
    std::vector<double> halfWidthM;

    explicit Ground(const Airport& a) {
        const world::LocalFrame frame(a.latDeg, a.lonDeg);
        for (const Apron& apron : a.aprons) {
            rings.emplace_back();
            for (const LatLon& p : apron.points) rings.back().push_back(frame.toLocal(p));
        }
        for (const Runway& r : a.runways) {
            runways.push_back({frame.toLocal({r.startLatDeg, r.startLonDeg}),
                               frame.toLocal({r.endLatDeg, r.endLonDeg})});
            halfWidthM.push_back(0.5 * ftToM(r.widthFt));
        }
    }
    bool insideRing(const Pt2& p, double radiusM) const {
        for (const std::vector<Pt2>& ring : rings) {
            if (ring.size() < 3 || !world::pointInRing(ring, p)) continue;
            bool clear = true;
            for (std::size_t i = 0; i < ring.size(); ++i)
                clear = clear && segM(p, ring[i], ring[(i + 1) % ring.size()]) >= radiusM - 0.01;
            if (clear) return true;
        }
        return false;
    }
    double pavementM(const Pt2& p) const {
        double nearest = 1e9;
        for (std::size_t i = 0; i < runways.size(); ++i) {
            const Pt2 &a = runways[i][0], &b = runways[i][1];
            const double lenM = distM(a, b);
            const double e = (b.eM - a.eM) / lenM, n = (b.nM - a.nM) / lenM;
            const double alongM = (p.eM - a.eM) * e + (p.nM - a.nM) * n;
            const double rightM = (p.eM - a.eM) * n - (p.nM - a.nM) * e;
            nearest =
                std::min(nearest, std::hypot(std::max({-alongM, alongM - lenM, 0.0}),
                                             std::max(std::fabs(rightM) - halfWidthM[i], 0.0)));
        }
        return nearest;
    }
};

// How far along its link a place is from the link's end at the dead end of a stand.
double fromEndM(const TaxiGraph& graph, const TaxiPlace& stand, const TaxiPlace& p) {
    const double lenM = graph.link(stand.link).lenM;
    return stand.alongM > 0.5 * lenM ? lenM - p.alongM : p.alongM;
}

// What is wrong with the spots and the links' room, "" when nothing is.
std::string wrong(const Airport& airport, const TaxiGraph& graph, const Parking& parking) {
    const Ground ground(airport);
    std::vector<int> gated;
    for (int i = 0; i < graph.gateCount(); ++i)
        gated.push_back(graph.node(graph.link(graph.gate(i).place.link).a).network);
    const auto lineM = [&graph](const Pt2& p, int link) {
        const TaxiLink& l = graph.link(link);
        double m = 1e9;
        for (int k = 1; k < l.count; ++k)
            m = std::min(m, segM(p, graph.points(l)[k - 1], graph.points(l)[k]));
        return m;
    };
    char text[200];
    const auto fail = [&text](const char* what, int a, double value) {
        std::snprintf(text, sizeof text, "%s: %d (%.2f)", what, a, value);
        return std::string(text);
    };
    for (int i = 0; i < parking.spotCount(); ++i) {
        const ParkingSpot& s = parking.spot(i);
        if (s.radiusM != 0.5 * kSpotSpacingM[static_cast<int>(s.size)]) return fail("radius", i, 0);
        for (int j = 0; j < parking.spotCount(); ++j) {
            const ParkingSpot& o = parking.spot(j);
            const double apartM = distM(s.at, o.at);
            if (j != i && apartM < s.radiusM + o.radiusM - 0.01) return fail("overlap", i, apartM);
            const double wayM = segM(o.at, s.jointAt, s.at);
            if (j != i && s.reachable && wayM < s.radiusM + o.radiusM - 0.5)
                return fail("way not clear", i, wayM);
        }
        if (!s.stand && !ground.insideRing(s.at, s.radiusM)) return fail("off the apron", i, 0);
        if (s.stand && !ground.insideRing(graph.node(graph.link(s.joint.link).a).at, 0) &&
            !ground.insideRing(graph.node(graph.link(s.joint.link).b).at, 0))
            return fail("stand's lane ends off the apron", i, 0);
        const double offRunwayM = ground.pavementM(s.at) - s.radiusM;
        if (offRunwayM < 59.9) return fail("near a runway", i, offRunwayM);
        for (int l = 0; l < graph.linkCount(); ++l) {
            if (s.stand && l == s.joint.link) continue;
            const double offM = lineM(s.at, l) - s.radiusM;
            // The others roll past a heavy one; it stands as far off as beside its own way.
            if (offM < (s.size == SpotSize::Heavy ? 35.99 : 7.5))
                return fail("on a taxiway", i, offM);
        }
        if (distM(graph.at(s.joint), s.jointAt) > 0.01) return fail("joint", i, 0);
        const double toJointM = distM(s.at, s.jointAt);
        // Beside a lane that keeps much free it may be further.
        const bool jets = s.size != SpotSize::Light;
        const float jointRoomM = graph.link(s.joint.link).roomM;
        const double widthM = jointRoomM >= 35.5 ? 36 : 21;
        if (toJointM > std::max(kSpotReachM, 2 * s.radiusM + widthM) + 0.01)
            return fail("joint too far", i, toJointM);
        const double headingE = std::sin(s.headingTrueRad), headingN = std::cos(s.headingTrueRad);
        if (s.stand) {
            // Back to the dead end, nose toward the junction, on its own lane.
            const TaxiLink& lane = graph.link(s.joint.link);
            const bool atB = s.joint.alongM > 0.5 * lane.lenM;
            const Pt2 end = graph.node(atB ? lane.b : lane.a).at;
            if (!lane.lane || std::fabs(distM(end, s.at) - 15) > 0.5 || toJointM > 0.01)
                return fail("stand", i, distM(end, s.at));
            if (headingE * (end.eM - s.at.eM) + headingN * (end.nM - s.at.nM) > -10)
                return fail("stand's heading", i, s.headingTrueRad);
        } else {
            const double ahead =
                headingE * (s.jointAt.eM - s.at.eM) + headingN * (s.jointAt.nM - s.at.nM);
            if (ahead < toJointM - 0.01) return fail("heading", i, s.headingTrueRad);
        }
        for (int j = 0; j < parking.spotCount(); ++j) {
            const ParkingSpot& o = parking.spot(j);
            if (s.reachable && !s.stand && o.stand && o.joint.link == s.joint.link &&
                fromEndM(graph, o.joint, s.joint) <
                    fromEndM(graph, o.joint, o.joint) + s.radiusM + o.radiusM - 0.5)
                return fail("way past a stand", i, fromEndM(graph, o.joint, s.joint));
        }
        if (s.reachable && jointRoomM < (jets ? 20.5 : 8.5))
            return fail("reachable along a lane without room", i, jointRoomM);
        const int network = graph.node(graph.link(s.joint.link).a).network;
        if (s.reachable && std::find(gated.begin(), gated.end(), network) == gated.end())
            return fail("reachable without a gate", i, network);
    }
    for (int l = 0; l < graph.linkCount(); ++l) {
        double roomM = 1e9;
        for (int i = 0; i < parking.spotCount(); ++i) {
            const ParkingSpot& s = parking.spot(i);
            if (!s.stand || s.joint.link != l) roomM = std::min(roomM, lineM(s.at, l) - s.radiusM);
        }
        const double saidM = graph.link(l).roomM;
        if (roomM < 40 ? std::fabs(saidM - roomM) > 0.01 : saidM < 40)
            return fail("room", l, saidM);
    }
    return "";
}

bool same(const Parking& a, const Parking& b) {
    if (a.spotCount() != b.spotCount() || a.parkedCount() != b.parkedCount()) return false;
    for (int i = 0; i < a.spotCount(); ++i) {
        const ParkingSpot &p = a.spot(i), &q = b.spot(i);
        if (p.at.eM != q.at.eM || p.at.nM != q.at.nM || p.size != q.size ||
            p.joint.link != q.joint.link || p.joint.alongM != q.joint.alongM ||
            p.headingTrueRad != q.headingTrueRad || p.stand != q.stand ||
            p.reachable != q.reachable || a.parkedType(i) != b.parkedType(i))
            return false;
    }
    return true;
}

// A large airport with room for more airliners than it gets: long aprons beside its taxiway.
// southM: the near edge of the one north of it. lane: a stand's taxilane south of it.
Airport largeField(double southM = 340, bool lane = false) {
    AirportBuilder b("XLRG", 45.0, -122.0, 100.0f, AirportType::Large);
    b.runway("09", "27", {0, 0}, {3200, 0}, 30, 30);
    b.taxiway({{0, 300}, {1550, 300}}, 23);
    b.taxiway({{1550, 300}, {3200, 300}}, 23);
    for (const double e : {0.0, 1550.0, 3200.0}) b.taxiway({{e, 300}, {e, 12}}, 23);
    b.apron({{200, southM}, {1500, southM}, {1500, 470}, {200, 470}});
    b.apron({{1600, 325}, {2900, 325}, {2900, 400}, {1600, 400}});
    b.apron({{200, 200}, {1500, 200}, {1500, 275}, {200, 275}});
    b.apron({{1600, 240}, {2900, 240}, {2900, 275}, {1600, 275}});  // too narrow for airliners
    if (lane) b.taxiway({{1000, 300}, {1000, 240}}, 8, TaxiwayKind::Taxilane);
    return b.airport;
}

// Two stands, the lane to the second passing close by the first.
Airport crossedStandsField() {
    AirportBuilder b("XCRS", 45.0, -122.0, 100.0f, AirportType::Medium);
    b.runway("09", "27", {0, 0}, {2000, 0}, 30, 30);
    b.taxiway({{0, 150}, {600, 150}}, 23);
    b.taxiway({{0, 150}, {0, 12}}, 23);
    b.taxiway({{600, 150}, {662, 150}}, 23);
    b.taxiway({{662, 150}, {750, 150}}, 23);
    b.taxiway({{600, 150}, {600, 213}}, 8, TaxiwayKind::Taxilane);
    b.taxiway({{662, 150}, {612, 268}}, 8, TaxiwayKind::Taxilane);
    b.apron({{570, 190}, {700, 190}, {700, 280}, {570, 280}});
    return b.airport;
}

std::vector<Airport> fixtures() {
    AirportBuilder farApron = taxiBuilder();
    farApron.taxiway({{0, 150}, {600, 150}}, 15);
    farApron.taxiway({{0, 150}, {0, 12}}, 15);
    farApron.apron({{100, 260}, {500, 260}, {500, 400}, {100, 400}});
    AirportBuilder noTaxiways = taxiBuilder();
    noTaxiways.apron({{100, 150}, {500, 150}, {500, 400}, {100, 400}});
    return {smallTaxiField(), kothLikeField(),  fsim::testing::kpdxSizedAirport(),
            largeField(),     largeField(325),  largeField(340, true),
            jetlessField(),   standsField(),    crossedStandsField(),
            concaveField(),   farApron.airport, noTaxiways.airport};
}

}  // namespace

// ---- spots -------------------------------------------------------------------------------------

TEST_CASE("parking: spot sizes of the shipped types") {
    const auto sizeOf = [](const char* id) {
        return spotSizeFor(shippedTypes()[static_cast<std::size_t>(typeIndex(id))]);
    };
    for (const char* id : {"c172p", "pa28", "c182", "c310"}) CHECK(sizeOf(id) == SpotSize::Light);
    for (const char* id : {"737", "A320", "global5000"}) CHECK(sizeOf(id) == SpotSize::Airliner);
    for (const char* id : {"787-8", "MD11", "B747"}) CHECK(sizeOf(id) == SpotSize::Heavy);
}

TEST_CASE("parking: spots clear each other, the taxiways and the runways") {
    for (const Airport& a : fixtures()) {
        CAPTURE(a.ident);
        const ParkedField f(a);
        CHECK(wrong(f.airport, *f.graph, *f.parking) == "");
    }
}

TEST_CASE("parking: where there are spots, and of what size") {
    // No apron a taxiway comes near, and no taxiways at all: nothing.
    const std::vector<Airport> all = fixtures();
    for (std::size_t i = all.size() - 2; i < all.size(); ++i) {
        CAPTURE(i);
        CHECK(ParkedField(all[i]).parking->spotCount() == 0);
    }
    // 44 m beyond the end of a lane: light ones, reachable.
    CHECK(ParkedField(smallTaxiField()).reachable(SpotSize::Light) >= 1);

    const ParkedField koth(kothLikeField());
    CHECK(koth.reachable(SpotSize::Light) >= 8);
    CHECK(koth.reachable(SpotSize::Airliner) >= 2);
    CHECK(koth.count(SpotSize::Airliner) <= 3);  // of the grid
    CHECK(koth.count(SpotSize::Heavy) == 0);

    const ParkedField strip(jetlessField());
    CHECK(strip.reachable(SpotSize::Light) >= 5);
    CHECK(strip.parking->spotCount() == strip.count(SpotSize::Light));

    // Both arms of the L.
    const ParkedField bent(concaveField());
    bool east = false, north = false;
    for (int i = 0; i < bent.parking->spotCount(); ++i) {
        east = east || bent.parking->spot(i).at.eM > 600;
        north = north || bent.parking->spot(i).at.nM > 300;
    }
    CHECK(east);
    CHECK(north);

    const ParkedField large(largeField());
    CHECK(large.count(SpotSize::Heavy) == 4);
    CHECK(large.count(SpotSize::Airliner) == 44);
    CHECK(large.count(SpotSize::Light) > 0);
    CHECK(large.count(SpotSize::Light) <= 40);
    CHECK(large.parking->spotCount() <= kMaxSpots);

    // A dense one: taxilanes all over the aprons.
    const ParkedField kpdx(fsim::testing::kpdxSizedAirport());
    CHECK(kpdx.count(SpotSize::Airliner) > 6);
    CHECK(kpdx.count(SpotSize::Light) == 40);
    CHECK(kpdx.reachable(SpotSize::Light) >= 10);
}

TEST_CASE("parking: a heavy one can taxi to a runway and back, with all the spots there") {
    // Airliners line the same taxiway, and a stand would fit 45 m from it.
    const ParkedField f(largeField(340, true));
    REQUIRE(f.reachable(SpotSize::Heavy) >= 2);
    REQUIRE(f.count(SpotSize::Airliner) == 44);
    CHECK(f.stands() == 0);
    auto search = std::make_unique<TaxiSearch>();
    for (int i = 0; i < f.parking->spotCount(); ++i) {
        const ParkingSpot& s = f.parking->spot(i);
        if (s.size != SpotSize::Heavy || !s.reachable) continue;
        CAPTURE(i);
        bool way = false;
        for (int g = 0; g < f.graph->gateCount() && !way; ++g)
            way = taxis(*f.graph, s.joint, f.graph->gate(g), 32.5, *search);
        CHECK(way);
    }
    int ends = 0;
    CHECK(endsServed(*f.graph, *f.parking, SpotSize::Heavy, 32.5, ends) == 2);
    CHECK(endsServed(*f.graph, *f.parking, SpotSize::Airliner, 18, ends) == 2);
    CHECK(ends == 2);
}

TEST_CASE("parking: a stand at the end of each taxilane, 48 m apart") {
    const ParkedField f(standsField());
    REQUIRE(f.stands() == kStandCount);
    for (int i = 0; i < kStandCount; ++i) {
        const ParkingSpot& s = f.parking->spot(i);  // the stands come first
        CHECK(s.stand);
        CHECK(s.size == SpotSize::Airliner);
        CHECK(s.reachable);
        CHECK(s.at.nM == doctest::Approx(215).epsilon(0.001));
        CHECK(std::fabs(wrapPi(s.headingTrueRad - kPi)) < 0.001);  // south, to the junction
    }
}

TEST_CASE("parking: a stand whose lane passes close by another is not reachable") {
    const ParkedField f(crossedStandsField());
    REQUIRE(f.stands() == 2);
    for (int i = 0; i < 2; ++i) {
        const ParkingSpot& s = f.parking->spot(i);
        CHECK(s.reachable == (s.at.eM < 601));
    }
}

TEST_CASE("parking: the same airport looks the same") {
    for (const Airport& a : {kothLikeField(), fsim::testing::kpdxSizedAirport()}) {
        CAPTURE(a.ident);
        ParkedField one(a), two(a);
        one.fill();
        two.fill();
        CHECK(same(*one.parking, *two.parking));
        one.build();  // over the old one, rooms and all
        one.fill();
        one.fill();
        CHECK(same(*one.parking, *two.parking));
        CHECK(wrong(one.airport, *one.graph, *one.parking) == "");
    }
}

// ---- who stands there ---------------------------------------------------------------------------

TEST_CASE("parking: 30 to 60 percent filled, with room left for arrivals") {
    for (Airport a : fixtures()) {
        // Some other idents: other shares and other choices.
        for (const char* ident : {"KAAA", "KBBB", "KCCC", "KDDD", "KEEE"}) {
            CAPTURE(a.ident);
            CAPTURE(ident);
            Airport named = a;
            named.ident = ident;
            ParkedField f(named);
            f.fill();
            const Parking& p = *f.parking;
            const int n = p.spotCount(), parked = p.parkedCount();
            CHECK(parked <= kMaxParked);
            CHECK(p.parkedTriangles() <= kMaxParkedTriangles);
            CHECK(parked <= std::max(1, static_cast<int>(0.6 * n)));
            // Unless 60 % of the reachable ones and all others are fewer than that.
            int may = 0;
            for (const SpotSize size : {SpotSize::Light, SpotSize::Airliner, SpotSize::Heavy}) {
                may +=
                    f.count(size) - f.reachable(size) + static_cast<int>(0.6 * f.reachable(size));
                CHECK(f.parkedOf(size, true) <= static_cast<int>(0.6 * f.reachable(size)));
            }
            const bool noTriangles = p.parkedTriangles() > kMaxParkedTriangles - 700;
            CHECK(
                (parked >= std::min({static_cast<int>(0.3 * n), kMaxParked, may}) || noTriangles));
            int triangles = 0, counted = 0;
            for (int i = 0; i < n; ++i) {
                const int t = p.parkedType(i);
                if (t < 0) continue;
                const TrafficType& type = shippedTypes()[static_cast<std::size_t>(t)];
                ++counted;
                triangles += type.shape.triangles;
                CHECK(spotSizeFor(type) == p.spot(i).size);
                CHECK(std::any_of(named.runways.begin(), named.runways.end(), [&](const Runway& r) {
                    return r.lengthFt >= type.minRunwayFt && (r.hard || !type.hardRunwayOnly);
                }));
            }
            CHECK(counted == parked);
            CHECK(triangles == p.parkedTriangles());
        }
    }
}

TEST_CASE("parking: a large airport has its airliners at the largest apron") {
    ParkedField f(largeField());
    f.fill();
    const int jets = f.parkedOf(SpotSize::Airliner) + f.parkedOf(SpotSize::Heavy);
    CHECK(jets == static_cast<int>(0.6 * kMaxParked));
    // One of the heavy ones for all that they are far from the middle, and no more than two.
    CHECK(f.parkedOf(SpotSize::Heavy) >= 1);
    CHECK(f.parkedOf(SpotSize::Heavy) <= 2);
    CHECK(f.parkedOf(SpotSize::Light) > 0);
    // The triangles run out before the 24th.
    CHECK(f.parking->parkedCount() >= 20);
    const Pt2 middle{850, 370.5};
    double farthestTakenM = 0, nearestEmptyM = 1e9;
    for (int i = 0; i < f.parking->spotCount(); ++i) {
        const ParkingSpot& s = f.parking->spot(i);
        if (s.size != SpotSize::Airliner) continue;
        if (f.parking->parkedType(i) >= 0)
            farthestTakenM = std::max(farthestTakenM, distM(s.at, middle));
        else
            nearestEmptyM = std::min(nearestEmptyM, distM(s.at, middle));
    }
    CHECK(farthestTakenM <= nearestEmptyM + 0.01);
}

TEST_CASE("parking: the player's start stays free, the rest is as it was") {
    ParkedField plain(kothLikeField());
    plain.fill();
    int taken = -1;
    for (int i = 0; i < plain.parking->spotCount() && taken < 0; ++i)
        if (plain.parking->parkedType(i) >= 0) taken = i;
    REQUIRE(taken >= 0);
    const Pt2 start{plain.parking->spot(taken).at.eM + 20, plain.parking->spot(taken).at.nM};

    ParkedField f(kothLikeField(), &start);
    f.fill();
    REQUIRE(f.parking->spotCount() == plain.parking->spotCount());
    int blocked = 0;
    for (int i = 0; i < f.parking->spotCount(); ++i) {
        const ParkingSpot& s = f.parking->spot(i);
        CHECK(s.blocked == (distM(s.at, start) < kKeepFreeM + s.radiusM));
        CHECK(s.at.eM == plain.parking->spot(i).at.eM);
        CHECK(s.reachable == plain.parking->spot(i).reachable);
        CHECK(f.parking->parkedType(i) == (s.blocked ? -1 : plain.parking->parkedType(i)));
        CHECK(f.parking->free(i) == (!s.blocked && f.parking->parkedType(i) < 0));
        if (s.blocked) CHECK_FALSE(f.parking->park(i, typeIndex("c172p"), shippedTypes().data()));
        blocked += s.blocked;
    }
    CHECK(blocked >= 1);
    CHECK(f.parking->spot(taken).blocked);
}

TEST_CASE("parking: park, unpark and hold") {
    ParkedField f(fsim::testing::kpdxSizedAirport());
    Parking& p = *f.parking;
    const int c172 = typeIndex("c172p");
    const std::vector<TrafficType>& types = shippedTypes();
    const int triangles = types[static_cast<std::size_t>(c172)].shape.triangles;
    REQUIRE(p.spotCount() > kMaxParked);

    for (int i = 0; i < kMaxParked; ++i) CHECK(p.park(i, c172, types.data()));
    CHECK_FALSE(p.park(kMaxParked, c172, types.data()));  // too many
    CHECK(p.parkedCount() == kMaxParked);
    CHECK(p.parkedTriangles() == kMaxParked * triangles);
    CHECK_FALSE(p.park(0, c172, types.data()));  // somebody is there
    p.unpark(0);
    p.unpark(0);
    CHECK(p.parkedCount() == kMaxParked - 1);
    CHECK(p.parkedTriangles() == (kMaxParked - 1) * triangles);
    CHECK(p.free(0));
    p.hold(0, 7);
    CHECK(p.heldBy(0) == 7);
    CHECK_FALSE(p.free(0));
    p.hold(0, 0);
    CHECK(p.free(0));
    CHECK(p.park(kMaxParked, c172, types.data()));

    // Too many triangles.
    std::vector<TrafficType> heavy = types;
    heavy[static_cast<std::size_t>(c172)].shape.triangles = kMaxParkedTriangles / 2 + 1;
    for (int i = 0; i < p.spotCount(); ++i) p.unpark(i);
    CHECK(p.park(0, c172, heavy.data()));
    CHECK_FALSE(p.park(1, c172, heavy.data()));
    CHECK(p.parkedCount() == 1);
    CHECK(p.parkedTriangles() == kMaxParkedTriangles / 2 + 1);

    // A held spot is not filled, and clear() forgets all.
    f.fill();
    int taken = -1;
    for (int i = 0; i < p.spotCount() && taken < 0; ++i)
        if (p.parkedType(i) >= 0) taken = i;
    REQUIRE(taken >= 0);
    p.hold(taken, 9);
    f.fill();
    CHECK(p.parkedType(taken) < 0);
    p.clear();
    CHECK(p.spotCount() == 0);
    CHECK(p.parkedCount() == 0);
    CHECK(p.parkedTriangles() == 0);
}

TEST_CASE("parking: a parked one's pose") {
    const ParkedField f(standsField());
    const FlatTerrain terrain(30);
    REQUIRE(f.parking->spotCount() > 0);
    const ParkingSpot& s = f.parking->spot(0);
    const TrafficPose p = parkedPose(s, f.runways, terrain);
    const Pt2 at = world::LocalFrame(45.0, -122.0).toLocal({p.latDeg, p.lonDeg});
    CHECK(distM(at, s.at) < 0.01);
    CHECK(p.altMslFt == doctest::Approx(mToFt(30)));
    CHECK(p.headingTrueRad == s.headingTrueRad);
    CHECK(p.onGround);
    CHECK(p.gearDown);
    CHECK(p.gsKt == 0);
}

// ---- size --------------------------------------------------------------------------------------

TEST_CASE("parking: nothing is allocated, and it is quick") {
    ParkedField f(fsim::testing::kpdxSizedAirport());
    const std::size_t before = fsim::test::allocationCount();
    f.build();
    f.fill();
    CHECK(fsim::test::allocationCount() == before);

    // Under 5 ms in RelWithDebInfo on a desktop; a wide bound for a busy CI machine.
    double bestMs = 1e9;
    for (int i = 0; i < 5; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        f.build();
        const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
        bestMs = std::min(bestMs, ms.count());
    }
    MESSAGE("build " << bestMs << " ms");
    CHECK(bestMs < 40);
}

// ---- a real pack, local only -------------------------------------------------------------------

TEST_CASE("parking: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE(dir);
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    for (const char* ident : {"KPDX", "KOTH", "KEUG", "KHIO", "KSEA", "KSFO"}) {
        CAPTURE(ident);
        const Airport* airport = nav.findAirport(ident);
        REQUIRE(airport);
        ParkedField f(*airport);
        double buildMs = 1e9;
        for (int i = 0; i < 5; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            f.build();
            const std::chrono::duration<double, std::milli> ms =
                std::chrono::steady_clock::now() - t0;
            buildMs = std::min(buildMs, ms.count());
        }
        f.fill();
        CHECK(wrong(f.airport, *f.graph, *f.parking) == "");
        double roomM = 1e9;
        for (int l = 0; l < f.graph->linkCount(); ++l)
            roomM = std::min<double>(roomM, f.graph->link(l).roomM);
        const auto by = [](int light, int airliner, int heavy) {
            return std::to_string(light) + "/" + std::to_string(airliner) + "/" +
                   std::to_string(heavy);
        };
        const SpotSize L = SpotSize::Light, A = SpotSize::Airliner, H = SpotSize::Heavy;
        char line[240];
        std::snprintf(line, sizeof line,
                      "%s: spots L/A/H %s (stands %d), reachable %s, parked %s (%d tris), "
                      "least room %.1f m, build %.2f ms",
                      ident, by(f.count(L), f.count(A), f.count(H)).c_str(), f.stands(),
                      by(f.reachable(L), f.reachable(A), f.reachable(H)).c_str(),
                      by(f.parkedOf(L), f.parkedOf(A), f.parkedOf(H)).c_str(),
                      f.parking->parkedTriangles(), roomM, buildMs);
        MESSAGE(line);
        int ends = 0;
        const int heavyEnds = endsServed(*f.graph, *f.parking, H, 32.5, ends);
        const int airlinerEnds = endsServed(*f.graph, *f.parking, A, 18, ends);
        std::snprintf(line, sizeof line, "%s: runway ends taxied to: heavy %d, airliner %d of %d",
                      ident, heavyEnds, airlinerEnds, ends);
        MESSAGE(line);
        const std::string id = ident;
        if (id == "KOTH") CHECK(f.reachable(L) >= 8);
        if (id == "KOTH") CHECK(f.reachable(A) >= 2);
        if (id == "KEUG") CHECK(f.count(A) >= 3);
        if (id == "KPDX") CHECK(f.count(A) >= 30);
        if (id == "KPDX" || id == "KSEA" || id == "KSFO") CHECK(heavyEnds >= 1);
    }
}

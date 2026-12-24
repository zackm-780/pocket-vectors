// S3: what the wheels roll on. Synthetic airports only.
#include <doctest/doctest.h>

#include <cmath>
#include <initializer_list>
#include <string_view>
#include <utility>
#include <vector>

#include "audio/GroundSurface.h"
#include "core/Geo.h"
#include "core/Units.h"

using namespace fsim;
using namespace fsim::audio;

namespace {

// Metres east and north of a field's reference point.
struct Field {
    double latDeg = 45.0, lonDeg = -123.0;
    LatLon at(double eastM, double northM) const {
        const double mPerDeg = kEarthRadiusM * kRadPerDeg;
        return {latDeg + northM / mPerDeg,
                wrap180(lonDeg + eastM / (mPerDeg * std::cos(degToRad(latDeg))))};
    }
};

Runway runway(const Field& f, double e0M, double n0M, double e1M, double n1M, float widthFt,
              bool hard) {
    Runway r;
    const LatLon a = f.at(e0M, n0M), b = f.at(e1M, n1M);
    r.thrLatDeg = r.startLatDeg = a.latDeg;
    r.thrLonDeg = r.startLonDeg = a.lonDeg;
    r.endLatDeg = b.latDeg;
    r.endLonDeg = b.lonDeg;
    r.widthFt = widthFt;
    r.hard = hard;
    return r;
}

std::vector<LatLon> points(const Field& f, std::initializer_list<std::pair<double, double>> list) {
    std::vector<LatLon> out;
    for (const auto& p : list) out.push_back(f.at(p.first, p.second));
    return out;
}

// A hard runway east-west, a grass one crossing it, a taxiway 100 m north and an L-shaped apron.
Airport testField(const Field& f = Field()) {
    Airport a;
    a.ident = "XGND";
    a.latDeg = f.latDeg;
    a.lonDeg = f.lonDeg;
    a.runways.push_back(runway(f, 750, -500, 750, 500, 100, false));
    a.runways.push_back(runway(f, 0, 0, 1500, 0, 150, true));
    Taxiway t;
    t.widthM = 15;
    t.points = points(f, {{0, 100}, {600, 100}, {1000, 140}});
    a.taxiways.push_back(t);
    Apron ap;
    ap.points = points(f, {{200, 120}, {400, 120}, {400, 250}, {300, 250}, {300, 180}, {200, 180}});
    a.aprons.push_back(ap);
    return a;
}

// -1 = on nothing, else the kind.
int kindAt(const Airport& a, const LatLon& p) {
    GroundKind k = GroundKind::Grass;
    return pavedAreaAt(a, p.latDeg, p.lonDeg, k) ? static_cast<int>(k) : -1;
}
constexpr int kNone = -1;
constexpr int kGrass = static_cast<int>(GroundKind::Grass);
constexpr int kPaved = static_cast<int>(GroundKind::Pavement);

class FakeNav : public NavDatabase {
public:
    std::vector<Airport> airports;
    mutable int searches = 0;

    std::vector<const Airport*> nearestAirports(double latDeg, double lonDeg, int maxCount,
                                                float maxDistNm) const override {
        ++searches;
        std::vector<const Airport*> out;
        for (const Airport& a : airports) {
            const double distNm = mToNm(greatCircleDistM(latDeg, lonDeg, a.latDeg, a.lonDeg));
            if (distNm <= maxDistNm && static_cast<int>(out.size()) < maxCount) out.push_back(&a);
        }
        return out;
    }
    const Airport* findAirport(std::string_view) const override { return nullptr; }
    std::vector<const Airport*> searchAirports(std::string_view, int) const override { return {}; }
    std::vector<const Navaid*> findNavaids(std::string_view) const override { return {}; }
    std::vector<Waypoint> findFixes(std::string_view) const override { return {}; }
    std::vector<const Airport*> airportsInBox(double, double, double, double) const override {
        return {};
    }
    float magVarDeg(double, double) const override { return 0; }
};

constexpr float kFrameS = 1.0f / 60.0f;

struct Roller {
    AircraftState s;
    GroundSurface ground;
    Roller() {
        s.valid = true;
        s.wowAny = true;
    }
    void moveTo(const LatLon& p) {
        s.latDeg = p.latDeg;
        s.lonDeg = p.lonDeg;
    }
    GroundKind frames(const NavDatabase* nav, int count) {
        GroundKind k = GroundKind::Grass;
        for (int i = 0; i < count; ++i) {
            s.simTimeS += kFrameS;
            k = ground.update(s, nav, kFrameS);
        }
        return k;
    }
};

}  // namespace

TEST_CASE("ground surface: runways, taxiways, aprons and the grass between them") {
    const Field f;
    const Airport a = testField(f);
    CHECK(kindAt(a, f.at(300, 0)) == kPaved);   // hard runway
    CHECK(kindAt(a, f.at(300, 22)) == kPaved);  // 150 ft wide: 22.9 m each side
    CHECK(kindAt(a, f.at(300, 24)) == kNone);
    CHECK(kindAt(a, f.at(1510, 0)) == kNone);     // past the end
    CHECK(kindAt(a, f.at(750, -300)) == kGrass);  // grass runway: on it, and it is soft
    CHECK(kindAt(a, f.at(750, 0)) == kPaved);     // where the two cross
    CHECK(kindAt(a, f.at(500, 100)) == kPaved);   // taxiway
    CHECK(kindAt(a, f.at(500, 110)) == kPaved);   // half its width plus 3 m
    CHECK(kindAt(a, f.at(500, 112)) == kNone);
    CHECK(kindAt(a, f.at(800, 120)) == kPaved);  // the bent segment
    CHECK(kindAt(a, f.at(250, 150)) == kPaved);  // apron
    CHECK(kindAt(a, f.at(350, 220)) == kPaved);
    CHECK(kindAt(a, f.at(250, 220)) == kNone);  // in the notch of the L
    CHECK(kindAt(a, f.at(600, 50)) == kNone);   // grass between runway and taxiway
}

TEST_CASE("ground surface: soft pavement is grass and a runway wins over a taxiway") {
    const Field f;
    Airport a = testField(f);
    a.taxiways[0].hard = false;
    a.aprons[0].hard = false;
    CHECK(kindAt(a, f.at(500, 100)) == kGrass);
    CHECK(kindAt(a, f.at(250, 150)) == kGrass);
    a.taxiways[0].hard = true;
    a.taxiways[0].points = points(f, {{750, -400}, {900, -400}});
    CHECK(kindAt(a, f.at(750, -400)) == kGrass);  // on the grass runway and the taxiway
    CHECK(kindAt(a, f.at(850, -400)) == kPaved);
    GroundKind k = GroundKind::Grass;
    const LatLon off = f.at(600, 50);
    CHECK_FALSE(pavedAreaAt(a, off.latDeg, off.lonDeg, k));
    CHECK(k == GroundKind::Grass);  // left alone
}

TEST_CASE("ground surface: displaced start, default widths") {
    const Field f;
    Airport a;
    a.runways.push_back(runway(f, 0, 0, 1000, 0, 0, true));
    const LatLon start = f.at(-300, 0);
    a.runways[0].startLatDeg = start.latDeg;
    a.runways[0].startLonDeg = start.lonDeg;
    CHECK(kindAt(a, f.at(-150, 0)) == kPaved);  // pavement before the threshold
    CHECK(kindAt(a, f.at(-320, 0)) == kNone);
    CHECK(kindAt(a, f.at(500, 11)) == kPaved);  // no width: 75 ft hard
    CHECK(kindAt(a, f.at(500, 12)) == kNone);
    a.runways[0].hard = false;
    CHECK(kindAt(a, f.at(500, 15)) == kGrass);  // and 100 ft soft
    CHECK(kindAt(a, f.at(500, 16)) == kNone);
    a.runways[0].startLatDeg = a.runways[0].startLonDeg = 0;  // no start: the threshold
    CHECK(kindAt(a, f.at(-150, 0)) == kNone);
}

TEST_CASE("ground surface: an airport on the 180th meridian") {
    Field f;
    f.lonDeg = 179.999;
    const Airport a = testField(f);
    REQUIRE(f.at(300, 0).lonDeg < 0);  // the runway crosses over
    CHECK(kindAt(a, f.at(20, 0)) == kPaved);
    CHECK(kindAt(a, f.at(300, 0)) == kPaved);
    CHECK(kindAt(a, f.at(350, 220)) == kPaved);
    CHECK(kindAt(a, f.at(600, 50)) == kNone);
}

TEST_CASE("ground surface: looked up on the ground only, at most once per 2 s") {
    const Field f;
    FakeNav nav;
    nav.airports.push_back(testField(f));
    Roller r;
    r.moveTo(f.at(300, 0));
    r.s.wowAny = false;
    CHECK(r.frames(&nav, 600) == GroundKind::Pavement);  // the answer before the first look-up
    CHECK(nav.searches == 0);
    r.s.wowAny = true;
    CHECK(r.frames(&nav, 1) == GroundKind::Pavement);  // at the touchdown
    CHECK(nav.searches == 1);
    r.frames(&nav, 599);  // 10 s rolling
    CHECK(nav.searches == 5);

    r.moveTo(f.at(600, 50));  // off onto the grass: seen within 0.1 s
    CHECK(r.frames(&nav, 7) == GroundKind::Grass);
    r.moveTo(f.at(300, 0));
    CHECK(r.frames(&nav, 7) == GroundKind::Pavement);
}

TEST_CASE("ground surface: no airport, and a restart somewhere else") {
    const Field first;
    Field second;
    second.latDeg = 10.0;
    FakeNav nav;
    nav.airports.push_back(testField(first));
    nav.airports.push_back(testField(second));

    Roller lost;
    lost.moveTo(Field{-20.0, 30.0}.at(0, 0));
    CHECK(lost.frames(&nav, 1) == GroundKind::Grass);
    Roller blind;
    blind.moveTo(first.at(300, 0));
    CHECK(blind.frames(nullptr, 1) == GroundKind::Grass);

    Roller r;
    r.moveTo(first.at(300, 0));
    CHECK(r.frames(&nav, 30) == GroundKind::Pavement);
    CHECK(nav.searches == 2);
    r.s.simTimeS = 0;  // a restart, already on the wheels at the other field
    r.moveTo(second.at(300, 0));
    CHECK(r.frames(&nav, 1) == GroundKind::Pavement);
    CHECK(nav.searches == 3);
    r.moveTo(second.at(600, 50));
    CHECK(r.frames(&nav, 7) == GroundKind::Grass);
}

#include "audio/GroundSurface.h"

#include <algorithm>
#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim::audio {
namespace {

constexpr int kSearchAirports = 4;
constexpr float kSearchRadiusNm = 5.0f;
constexpr float kHardWidthFt = 75.0f, kSoftWidthFt = 100.0f;  // runways with no published width
constexpr double kTaxiwayWidthM = 15.0;
constexpr double kTaxiwayMarginM = 3.0;  // fillets and wide corners
constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;

struct PointM {
    double xM, yM;  // east, north
};

// A flat frame centred on the aircraft: plenty for the size of an airport.
struct LocalFrame {
    double latDeg, lonDeg, cosLat;
    PointM at(double lat, double lon) const {
        return {wrap180(lon - lonDeg) * cosLat * kMPerDeg, (lat - latDeg) * kMPerDeg};
    }
};

// Distance from the frame's origin to the segment a..b.
double distToSegmentM(const PointM& a, const PointM& b) {
    const double dx = b.xM - a.xM, dy = b.yM - a.yM;
    const double len2 = dx * dx + dy * dy;
    const double t = len2 > 0 ? std::clamp(-(a.xM * dx + a.yM * dy) / len2, 0.0, 1.0) : 0.0;
    return std::hypot(a.xM + t * dx, a.yM + t * dy);
}

bool onRunway(const Runway& r, const LocalFrame& f) {
    // The pavement starts before a displaced threshold, when the data has that point.
    const bool noStart = r.startLatDeg == 0.0 && r.startLonDeg == 0.0;
    const PointM a = noStart ? f.at(r.thrLatDeg, r.thrLonDeg) : f.at(r.startLatDeg, r.startLonDeg);
    const PointM b = f.at(r.endLatDeg, r.endLonDeg);
    const double dx = b.xM - a.xM, dy = b.yM - a.yM;
    const double lenM = std::hypot(dx, dy);
    if (lenM < 1.0) return false;
    const double alongM = -(a.xM * dx + a.yM * dy) / lenM;
    const double crossM = (a.xM * dy - a.yM * dx) / lenM;
    const double widthM = ftToM(r.widthFt > 0 ? r.widthFt : (r.hard ? kHardWidthFt : kSoftWidthFt));
    return alongM >= 0 && alongM <= lenM && std::fabs(crossM) <= widthM * 0.5;
}

bool onTaxiway(const Taxiway& t, const LocalFrame& f) {
    const double reachM = (t.widthM > 0 ? t.widthM : kTaxiwayWidthM) * 0.5 + kTaxiwayMarginM;
    for (size_t i = 1; i < t.points.size(); ++i) {
        const PointM a = f.at(t.points[i - 1].latDeg, t.points[i - 1].lonDeg);
        const PointM b = f.at(t.points[i].latDeg, t.points[i].lonDeg);
        if (distToSegmentM(a, b) <= reachM) return true;
    }
    return false;
}

// Point in polygon (even-odd): count the edges that cross the ray going east from the origin.
bool onApron(const Apron& ap, const LocalFrame& f) {
    const size_t n = ap.points.size();
    if (n < 3) return false;
    bool inside = false;
    PointM prev = f.at(ap.points[n - 1].latDeg, ap.points[n - 1].lonDeg);
    for (const LatLon& p : ap.points) {
        const PointM cur = f.at(p.latDeg, p.lonDeg);
        if ((cur.yM > 0) != (prev.yM > 0)) {
            const double xAtM = cur.xM - cur.yM * (prev.xM - cur.xM) / (prev.yM - cur.yM);
            if (xAtM > 0) inside = !inside;
        }
        prev = cur;
    }
    return inside;
}

// Is the origin on any of these? Where a hard and a soft one overlap, the hard one is there.
template <class T, class Hit>
bool hitAny(const std::vector<T>& items, const LocalFrame& f, Hit hit, GroundKind& out) {
    bool found = false;
    for (const T& item : items) {
        if (!hit(item, f)) continue;
        found = true;
        out = item.hard ? GroundKind::Pavement : GroundKind::Grass;
        if (item.hard) break;
    }
    return found;
}

}  // namespace

bool pavedAreaAt(const Airport& a, double latDeg, double lonDeg, GroundKind& out) {
    const LocalFrame f{latDeg, lonDeg, std::cos(degToRad(latDeg))};
    return hitAny(a.runways, f, onRunway, out) || hitAny(a.taxiways, f, onTaxiway, out) ||
           hitAny(a.aprons, f, onApron, out);
}

GroundKind GroundSurface::update(const AircraftState& s, const NavDatabase* nav, float dtS) {
    const bool restarted = s.simTimeS < prevSimTimeS_;
    prevSimTimeS_ = s.simTimeS;
    if (!s.valid || !s.wowAny) {
        onGround_ = false;
        return kind_;
    }
    const float stepS = std::isfinite(dtS) && dtS > 0 ? dtS : 0.0f;
    airportsAgeS_ += stepS;
    pointAgeS_ += stepS;
    const bool fresh = !onGround_ || restarted || nav != nav_;
    onGround_ = true;

    const bool search = fresh || airportsAgeS_ >= kAirportsS;
    if (search) {
        airportsAgeS_ = 0;
        nav_ = nav;
        count_ = 0;
        if (nav) {
            for (const Airport* a :
                 nav->nearestAirports(s.latDeg, s.lonDeg, kSearchAirports, kSearchRadiusNm)) {
                if (count_ < kAirports) airports_[count_++] = a;
            }
        }
    }
    if (search || pointAgeS_ >= kPointS) {
        pointAgeS_ = 0;
        kind_ = GroundKind::Grass;
        for (int i = 0; i < count_; ++i) {
            if (pavedAreaAt(*airports_[i], s.latDeg, s.lonDeg, kind_)) break;
        }
    }
    return kind_;
}

}  // namespace fsim::audio

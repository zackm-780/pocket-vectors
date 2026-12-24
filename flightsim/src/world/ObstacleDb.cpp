#include "world/ObstacleDb.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string_view>
#include <tuple>

#include "core/Csv.h"
#include "core/Log.h"

namespace fsim::world {
namespace {

// Far past anything real; keeps a garbled number from becoming an infinite float.
constexpr double kMaxHeightFt = 1e5;
constexpr int kMaxQuantity = 999;
constexpr std::uint32_t kKeysPerRow = 1441;  // 360 / kCellDeg columns, and one for lon = 180

// Row or column of a coordinate, counted from -90 or -180. It never decreases as the coordinate
// grows, so the cells of a box's two edges bracket everything inside the box.
std::uint32_t cellIndex(double deg, double minDeg) {
    return static_cast<std::uint32_t>((deg - minDeg) / ObstacleDb::kCellDeg);
}

std::uint32_t cellKey(const Obstacle& o) {
    return cellIndex(o.latDeg, -90) * kKeysPerRow + cellIndex(o.lonDeg, -180);
}

// The whole field as a finite number ("45.5abc", "", "nan" and "inf" fail).
bool parseNumber(std::string_view s, double& out) {
    if (s.empty() || s.size() > 31) return false;
    char buf[32];
    std::memcpy(buf, s.data(), s.size());
    buf[s.size()] = '\0';
    char* end = nullptr;
    out = std::strtod(buf, &end);
    return end == buf + s.size() && std::isfinite(out);
}

ObstacleKind parseKind(std::string_view s) {
    if (s == "tower") return ObstacleKind::Tower;
    if (s == "building") return ObstacleKind::Building;
    if (s == "turbine") return ObstacleKind::Turbine;
    if (s == "pylon") return ObstacleKind::Pylon;
    if (s == "stack") return ObstacleKind::Stack;
    if (s == "tank") return ObstacleKind::Tank;
    if (s == "bridge") return ObstacleKind::Bridge;
    return ObstacleKind::Other;
}

ObstacleLighting parseLighting(std::string_view s) {
    if (s == "none") return ObstacleLighting::None;
    if (s == "red") return ObstacleLighting::Red;
    if (s == "white") return ObstacleLighting::White;
    if (s == "dual") return ObstacleLighting::Dual;
    return ObstacleLighting::Unknown;
}

}  // namespace

bool ObstacleDb::load(const std::string& path) {
    const auto start = std::chrono::steady_clock::now();
    obstacles_.clear();
    cells_.clear();
    stats_ = {};

    CsvReader csv;
    if (!csv.open(path)) {
        LOG_INFO("obstacles: no obstacles.csv (%s)", path.c_str());
        return false;
    }
    const int cLat = csv.column("lat_deg"), cLon = csv.column("lon_deg"),
              cAgl = csv.column("agl_ft"), cTop = csv.column("amsl_ft"), cKind = csv.column("kind"),
              cLight = csv.column("lighting"), cQty = csv.column("quantity");
    if (cLat < 0 || cLon < 0 || cAgl < 0 || cTop < 0 || cKind < 0) {
        LOG_WARN("obstacles: %s lacks a needed column; ignored", path.c_str());
        return false;
    }

    while (csv.next()) {
        double lat, lon, agl, top, qty;
        // An empty kind is a row cut off before it; a kind we don't know is only Other.
        if (!parseNumber(csv.field(cLat), lat) || std::fabs(lat) > 90 ||
            !parseNumber(csv.field(cLon), lon) || std::fabs(lon) > 180 ||
            !parseNumber(csv.field(cAgl), agl) || agl <= 0 || agl > kMaxHeightFt ||
            !parseNumber(csv.field(cTop), top) || std::fabs(top) > kMaxHeightFt ||
            csv.field(cKind).empty()) {
            ++stats_.skippedRows;
            continue;
        }
        Obstacle o;
        o.latDeg = lat;
        o.lonDeg = lon;
        o.heightAglFt = static_cast<float>(agl);
        o.topMslFt = static_cast<float>(top);
        o.kind = parseKind(csv.field(cKind));
        o.lighting = parseLighting(csv.field(cLight));
        if (parseNumber(csv.field(cQty), qty) && qty >= 1 && qty == std::floor(qty))
            o.quantity = static_cast<int>(std::min<double>(qty, kMaxQuantity));
        obstacles_.push_back(o);
    }

    // Height breaks a tie in position, so the order does not depend on the file's.
    std::sort(obstacles_.begin(), obstacles_.end(), [](const Obstacle& a, const Obstacle& b) {
        return std::make_tuple(cellKey(a), a.latDeg, a.lonDeg, a.heightAglFt) <
               std::make_tuple(cellKey(b), b.latDeg, b.lonDeg, b.heightAglFt);
    });
    indexCells();
    stats_.loadMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    LOG_INFO("obstacles: %zu in %zu cells, %zu rows skipped, %.1f ms", obstacles_.size(),
             stats_.cells, stats_.skippedRows, stats_.loadMs);
    return true;
}

void ObstacleDb::indexCells() {
    cells_.clear();
    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
        const std::uint32_t key = cellKey(obstacles_[i]);
        if (cells_.empty() || cells_.back().key != key)
            cells_.push_back({key, static_cast<std::uint32_t>(i)});
    }
    stats_.cells = cells_.size();
}

std::size_t ObstacleDb::remove(const std::vector<const Obstacle*>& gone) {
    std::vector<char> out(obstacles_.size(), 0);
    const std::less<const Obstacle*> before;  // a total order, also for a pointer from elsewhere
    const Obstacle* const first = obstacles_.data();
    for (const Obstacle* o : gone)
        if (!before(o, first) && before(o, first + obstacles_.size())) out[o - first] = 1;
    std::size_t kept = 0;
    for (std::size_t i = 0; i < obstacles_.size(); ++i)
        if (!out[i]) obstacles_[kept++] = obstacles_[i];  // stays sorted
    const std::size_t removed = obstacles_.size() - kept;
    obstacles_.resize(kept);
    indexCells();
    return removed;
}

void ObstacleDb::inBox(double southDeg, double westDeg, double northDeg, double eastDeg,
                       std::vector<const Obstacle*>& out) const {
    out.clear();
    // Written so that a NaN edge fails too.
    if (!(southDeg < northDeg && westDeg < eastDeg)) return;
    // Clamped as doubles: a huge or infinite edge must not reach the integer conversion.
    const std::uint32_t row0 = cellIndex(std::clamp(southDeg, -90.0, 90.0), -90),
                        row1 = cellIndex(std::clamp(northDeg, -90.0, 90.0), -90),
                        col0 = cellIndex(std::clamp(westDeg, -180.0, 180.0), -180),
                        col1 = cellIndex(std::clamp(eastDeg, -180.0, 180.0), -180);
    auto cell = cells_.begin();
    for (std::uint32_t row = row0; row <= row1; ++row) {
        cell = std::lower_bound(cell, cells_.end(), row * kKeysPerRow + col0,
                                [](const Cell& c, std::uint32_t key) { return c.key < key; });
        for (; cell != cells_.end() && cell->key <= row * kKeysPerRow + col1; ++cell) {
            const auto next = cell + 1;
            const std::size_t end = next == cells_.end() ? obstacles_.size() : next->first;
            for (std::size_t i = cell->first; i < end; ++i) {
                const Obstacle& o = obstacles_[i];
                if (o.latDeg >= southDeg && o.latDeg < northDeg && o.lonDeg >= westDeg &&
                    o.lonDeg < eastDeg)
                    out.push_back(&o);
            }
        }
    }
}

}  // namespace fsim::world

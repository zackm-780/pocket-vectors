#pragma once
// W9a: the pack's obstacles (data/nav/obstacles.csv, FAA Digital Obstacle File; optional): towers,
// buildings, turbines and other things that stick up, held in a grid of 0.25 degree cells. Pure
// data, no GL.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fsim::world {

enum class ObstacleKind : std::uint8_t {
    Tower,
    Building,
    Turbine,
    Pylon,
    Stack,
    Tank,
    Bridge,
    Other
};
enum class ObstacleLighting : std::uint8_t { None, Red, White, Dual, Unknown };

struct Obstacle {
    double latDeg = 0, lonDeg = 0;
    float heightAglFt = 0;  // above the ground
    float topMslFt = 0;
    ObstacleKind kind = ObstacleKind::Other;
    ObstacleLighting lighting = ObstacleLighting::Unknown;
    int quantity = 1;  // several of the same at one place
};

struct ObstacleDbStats {
    std::size_t skippedRows = 0;
    std::size_t cells = 0;  // cells with at least one obstacle
    double loadMs = 0;
};

class ObstacleDb {
public:
    static constexpr double kCellDeg = 0.25;

    // Replaces what was loaded. False: no usable file (missing, or without a needed column), and
    // the db is empty.
    bool load(const std::string& path);

    // The obstacles in [south, north) x [west, east), so boxes side by side never share one. Clears
    // `out` first and keeps its capacity, so a reused vector stops allocating. No wrap at 180
    // degrees: a box with west >= east is empty, split it at the date line. The pointers are valid
    // until the next load() or remove().
    void inBox(double southDeg, double westDeg, double northDeg, double eastDeg,
               std::vector<const Obstacle*>& out) const;

    // W9b: takes these out (pointers from inBox) and returns how many went. Every pointer into
    // the db becomes invalid.
    std::size_t remove(const std::vector<const Obstacle*>& gone);

    std::size_t size() const { return obstacles_.size(); }
    bool empty() const { return obstacles_.empty(); }
    const ObstacleDbStats& stats() const { return stats_; }

private:
    void indexCells();  // cells_ and stats_.cells from the sorted obstacles_

    struct Cell {
        std::uint32_t key;    // latitude row, then longitude column
        std::uint32_t first;  // index in obstacles_; the cell ends where the next one starts
    };
    std::vector<Obstacle> obstacles_;  // by cell, latitude, longitude, height
    std::vector<Cell> cells_;          // the non-empty cells, by key
    ObstacleDbStats stats_;
};

}  // namespace fsim::world

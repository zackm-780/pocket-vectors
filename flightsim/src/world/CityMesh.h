#pragma once
// W9c: city blocks, low boxes (2 to 4 storeys) on the ground that the land cover calls Urban. They
// are made up: where one stands, and how it looks, comes from a hash of its place, so it is the same
// every time. Not solid. Pure logic, no GL. world/CityBlocks.h draws it.
//
// A city tile is a terrain tile of level 13: 1.22 km north to south, inside one finest data tile.
// It is split into lots of about 76 m; a lot has one box or none. The boxes of a tile are sorted by
// how far away they are still shown, farthest first, so a tile is drawn as a prefix of its indices.

#include <array>
#include <cstdint>
#include <vector>

#include "core/Geo.h"
#include "core/NavDatabase.h"
#include "core/TerrainQuery.h"
#include "world/TaxiwayGeometry.h"  // Pt2
#include "world/terrain/TileScheme.h"

namespace fsim::world {

// ---- lots --------------------------------------------------------------------------------------

constexpr int kCityTileLevel = 13;
constexpr double kCityLotM = 76.0;  // about: the tile holds a whole number of lots each way

struct CityLots {
    int rows = 0, cols = 0;  // northward, eastward
    int count() const { return rows * cols; }
};
CityLots cityLots(const terrain::TileId& tile);

// ---- what is shown how far away ----------------------------------------------------------------

struct CityDetail {
    double rangeM = 4000;      // nothing beyond
    double fullDetailM = 600;  // all boxes within
};
// Out to where box `index` (from 0, in the tile's order) of a tile with `lots` lots is shown: the
// density goes down with the square of the distance, so on the screen it stays about even.
double cityFadeOutM(int index, int lots, const CityDetail& detail);
// How many boxes of a tile, from the first, may be seen from nearestM away (to its nearest point).
int cityBoxesShown(int boxes, int lots, const CityDetail& detail, double nearestM);

// ---- boxes -------------------------------------------------------------------------------------

constexpr double kCityStoreyM = 3.3, kCityParapetM = 0.7;
constexpr double kCityStreetM = 6.0;         // at least, from a box to the edge of its lot
constexpr double kCityMaxGroundStepM = 6.0;  // under the corners of a box: no box on a steep slope
// A box reaches this far below the ground at its middle. One whose lowest corner is farther below
// the middle than that is left out too.
constexpr double kCitySinkM = 5.0;

struct CityBox {
    double latDeg = 0, lonDeg = 0;  // its middle
    float groundM = 0;              // MSL, there
    float halfEastM = 0, halfNorthM = 0, heightM = 0;
    std::array<std::uint8_t, 3> rgb{};
    std::uint8_t light = 0;  // at night: 0..127 warm, 128..255 cool, from dark to bright
    float fadeOutM = 0;      // cityFadeOutM
};

// The boxes of one tile on the terrain as it is loaded now, in the order they are drawn. nav may be
// nullptr (no airports). Replaces `out` and keeps its capacity.
void placeCityBoxes(const terrain::TileId& tile, const TerrainQuery& terrain,
                    const NavDatabase* nav, const CityDetail& detail, std::vector<CityBox>& out);

// ---- clear of airports -------------------------------------------------------------------------

constexpr double kCityRunwayClearM = 150.0;  // from the pavement
constexpr double kCityPlainRunwayClearM =
    250.0;                                   // without taxiway and apron data: the game makes up
                                             // an apron and buildings there
constexpr double kCityTaxiwayClearM = 60.0;  // from the edge of a taxiway or an apron
constexpr double kCityApproachNm = 5.0;      // before every threshold ...
constexpr double kCityApproachHalfWidthM = 150.0;  // ... beside the extended centerline ...
constexpr double kCityApproachSlopeDeg = 2.0;      // ... no roof above this slope up from it

// The runways, taxiways and aprons that matter to one tile, in metres from its middle.
class CityClearance {
public:
    // Looks up the airports around the tile; nav may be nullptr.
    CityClearance(const terrain::TileId& tile, const NavDatabase* nav);
    // Whether a box may stand with its middle at `at`, no part of it farther than reachM from there
    // and its roof at topMslM. Only valid for points inside the tile this object was made for: the
    // runways, taxiways and aprons that cannot reach it, with a small slack, are left out.
    bool clear(const Pt2& at, double reachM, double topMslM) const;

private:
    struct Strip {  // a runway or a straight piece of a taxiway, or an edge of an apron
        Pt2 a, b;
        double clearM = 0;  // from the line a - b
    };
    struct Approach {
        Pt2 threshold;
        double ux = 0, uy = 0;  // away from the runway, unit
        double thresholdMslM = 0;
    };
    std::vector<Strip> strips_;
    std::vector<Approach> approaches_;
    std::vector<std::vector<Pt2>> aprons_;
};

// ---- mesh --------------------------------------------------------------------------------------

constexpr int kCityBoxTriangles = 10;  // four walls and a roof: the floor is in the ground
constexpr int kCityBoxVertices = 20;

struct CityVertex {  // 28 bytes
    float midM[3];   // the box's middle on the ground, from the mesh anchor, ECEF axes
    // xyz: from there to the vertex, ECEF axes, in kCityOffsetPerM ths of a metre. w: the box's
    // fadeOutM in metres. The whole box moves by them, so that it stays a box.
    std::int16_t offset[4];
    std::int8_t normal[4];  // ECEF axes, times 127. w: the box's height in kCityHeightPerM ths
    std::uint8_t rgba[4];   // a: CityBox::light
};
constexpr float kCityOffsetPerM = 64.0f;
constexpr float kCityHeightPerM = 8.0f;

struct CityMesh {
    Ecef anchor;                  // the tile's middle at sea level
    float upEcef[3] = {0, 0, 1};  // there; the boxes stand along it
    float minM = 0, maxM = 0;     // MSL, lowest and highest point of any box
    std::vector<CityVertex> verts;
    std::vector<std::uint16_t> indices;  // triangles, counterclockwise from outside, box after box
};
// Replaces `out` and keeps its capacity.
void buildCityMesh(const terrain::TileId& tile, const std::vector<CityBox>& boxes, CityMesh& out);

}  // namespace fsim::world

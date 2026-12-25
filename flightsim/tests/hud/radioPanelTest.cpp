// A7: the radio panel's two rows (HUD.md section 3): its zone keeps clear of the LOC scale, the
// status panel and the nav box at 640 x 480 and 16:9, a full row fits, and nothing is drawn
// outside the zone.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstring>
#include <vector>

#include "hud/RadioList.h"  // A9
#include "hud/RadioPanel.h"

using namespace fsim;

namespace {

bool overlaps(const HudRect& a, const HudRect& b) {
    return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}

void setRow(traffic::RadioText::Row& row, const char* text, int stationAt, int stationLen,
            bool readBack) {
    REQUIRE(std::strlen(text) <= static_cast<std::size_t>(traffic::kRadioRowChars));
    std::snprintf(row.text, sizeof row.text, "%s", text);
    row.stationAt = stationAt;
    row.stationLen = stationLen;
    row.readBack = readBack;
}

// Two rows of 50 characters, commas (the only glyph below the baseline) to both ends.
traffic::RadioText fullRows() {
    traffic::RadioText t;
    const char* a = ",ORTH BEND TRAFFIC, SKYHAWK 52B, LEFT BASE 31R, N,";
    const char* b = ",ASKA 452, CLEARED TO LAND 28R, NUMBER 2, W 270/1,";
    CHECK(std::strlen(a) == 50);
    CHECK(std::strlen(b) == 50);
    setRow(t.rows[0], a, 0, 18, false);
    setRow(t.rows[1], b, 0, 9, true);
    return t;
}

const gfx::GlApi noGl{};  // records the geometry, draws nothing

struct Drawn {
    Renderer2D r{noGl, gfx::GlFlavor::Es2};
    std::vector<Renderer2D::Vertex> v;
    Drawn(const traffic::RadioText& text, int widthPx, bool outline) {
        r.begin(widthPx, 480);
        r.setOutline(outline);
        drawRadioPanel(r, text, colors::kHudGreen);
        r.end();
        v.assign(r.batchData(), r.batchData() + r.batchVertexCount());
    }
};

int outside(const std::vector<Renderer2D::Vertex>& v, const HudRect& z, float tolerancePx) {
    int n = 0;
    for (const Renderer2D::Vertex& p : v)
        if (p.x < z.x - tolerancePx || p.x > z.x + z.w + tolerancePx || p.y < z.y - tolerancePx ||
            p.y > z.y + z.h + tolerancePx)
            ++n;
    return n;
}

}  // namespace

TEST_CASE("hud radio: the zone keeps clear of the LOC scale, the status panel and the nav box") {
    const HudRect& z = hudzones::kRadioPanel;
    CHECK(z.x == 16);
    CHECK(z.x + z.w == 356);
    CHECK(z.y == 403);
    CHECK(z.y + z.h == hudzones::kStatusPanelTopPx);
    // The LOC scale's tallest symbols: the deviation diamond (+-7) and its pegged mark.
    constexpr float kLocHalfHeightPx = 7 + 2;  // with stroke and outline
    CHECK(hudzones::kLocScaleY + kLocHalfHeightPx < z.y);
    // The nav box is right anchored, so a wider canvas moves it further away.
    for (float vw : {640.0f, 480.0f * 16.0f / 9.0f}) {
        INFO(vw);
        const HudRect navBox{vw - 640 + hudzones::kNavBox.x, hudzones::kNavBox.y,
                             hudzones::kNavBox.w, hudzones::kNavBox.h};
        CHECK_FALSE(overlaps(z, navBox));
        CHECK(z.x + z.w < navBox.x);
        CHECK_FALSE(overlaps(z, {0, hudzones::kStatusPanelTopPx, vw, 50}));
    }
    // 50 characters of size S.
    CHECK(traffic::kRadioRowChars * StrokeFont::advancePx(TextSize::S) <= z.w);
}

TEST_CASE("hud radio: two full rows stay inside the zone") {
    for (int width : {640, 853}) {
        INFO(width);
        const Drawn strokes(fullRows(), width, false);
        CHECK(strokes.v.size() > 1000);
        CHECK(outside(strokes.v, hudzones::kRadioPanel, 0.0f) == 0);
        // The dark outline may bleed a pixel and a half: under a comma of row 2.
        const Drawn outlined(fullRows(), width, true);
        CHECK(outlined.v.size() > strokes.v.size());
        CHECK(outside(outlined.v, hudzones::kRadioPanel, 1.5f) == 0);
    }
}

TEST_CASE("hud radio: station in the accent color, a read back dimmer, one monospaced line") {
    traffic::RadioText t;
    setRow(t.rows[0], "AB, CD", 4, 2, false);
    const Drawn d(t, 640, false);
    const float adv = StrokeFont::advancePx(TextSize::S);
    const float stationFrom = hudzones::kRadioPanel.x + 4 * adv;
    int white = 0, green = 0;
    for (const Renderer2D::Vertex& v : d.v) {
        CHECK(v.a == doctest::Approx(0.85 * 255).epsilon(0.01));
        if (v.r == 255) {
            ++white;
            CHECK(v.x < stationFrom);
        } else {
            ++green;
            CHECK(v.x >= stationFrom);
            CHECK(v.x < stationFrom + 2 * adv);
        }
    }
    CHECK(white > 0);
    CHECK(green > 0);
    t.rows[0].readBack = true;
    for (const Renderer2D::Vertex& v : Drawn(t, 640, false).v)
        CHECK(v.a == doctest::Approx(0.6 * 255).epsilon(0.01));
}

TEST_CASE("hud radio: empty rows draw nothing") {
    CHECK(Drawn(traffic::RadioText{}, 640, true).v.empty());
    traffic::RadioText one;
    setRow(one.rows[0], "TOWER", 0, 5, false);
    for (const Renderer2D::Vertex& v : Drawn(one, 640, false).v) CHECK(v.y < 417);
}

// ---- A9: the tower's list --------------------------------------------------------------------

namespace {

struct DrawnList {
    Renderer2D r{noGl, gfx::GlFlavor::Es2};
    std::vector<Renderer2D::Vertex> v;
    DrawnList(const traffic::PlayerCalls& calls, const char* station, int widthPx) {
        r.begin(widthPx, 480);
        r.setOutline(false);
        drawRadioList(r, calls, station, colors::kHudGreen);
        r.end();
        v.assign(r.batchData(), r.batchData() + r.batchVertexCount());
    }
};

// Every choice, with names as long as a station's can be.
traffic::PlayerCalls fullList() {
    traffic::PlayerCalls c;
    c.fits = traffic::PlayerCall::Inbound;
    c.no = traffic::RadioNo::None;
    c.others = {traffic::PlayerCall::SayAgain, traffic::PlayerCall::Option,
                traffic::PlayerCall::Leaving, traffic::PlayerCall::OtherTower};
    std::snprintf(c.other, sizeof c.other, "WWWWWWWW WWWWWWW");
    return c;
}

}  // namespace

TEST_CASE("hud radio: the list's zone hides nothing that is read while flying") {
    const HudRect z = hudzones::kRadioList;  // centred: the same at every width
    CHECK(z.x + z.w * 0.5f == 320);
    // Under the heading tape and its value box.
    CHECK(z.y > hudzones::kHeadingTape.y + 20);
    // Above the flight path marker's usual region (the boresight and below it), so above the
    // warnings, the messages, the LOC scale and the radio's rows too.
    CHECK(z.y + z.h < hudzones::kCenterY - 40);
    CHECK(z.y + z.h < hudzones::kWarningBaselinePx - 40);
    CHECK(z.y + z.h < hudzones::kMessageBaselinePx);
    CHECK(z.y + z.h < hudzones::kLocScaleY);
    CHECK_FALSE(overlaps(z, hudzones::kRadioPanel));
    // Between the tapes, and clear of the GS scale (its label is 48 px above the middle).
    CHECK(z.x > hudzones::kTapeMarginPx + hudzones::kTapeWidthPx);
    CHECK(z.x + z.w < 640 - hudzones::kTapeMarginPx - hudzones::kTapeWidthPx);
    CHECK(z.y + z.h < hudzones::kCenterY - 48 - 9);
}

TEST_CASE("hud radio: the longest list stays on its plate") {
    for (int width : {640, 853}) {
        CAPTURE(width);
        const HudRect zone = hudzones::kRadioList;
        const HudRect z{zone.x + (static_cast<float>(width) - 640) * 0.5f, zone.y, zone.w, zone.h};
        const DrawnList full(fullList(), "WWWWWWWW WWWWWWW", width);
        CHECK(full.v.size() > 500);
        CHECK(outside(full.v, z, 0.0f) == 0);
        for (const traffic::RadioNo no :
             {traffic::RadioNo::TrafficOff, traffic::RadioNo::ChatterOff, traffic::RadioNo::NoTower,
              traffic::RadioNo::TowerClosed, traffic::RadioNo::TooFar,
              traffic::RadioNo::AtTheRunway}) {
            traffic::PlayerCalls c;
            c.no = no;
            CHECK(outside(DrawnList(c, "", width).v, z, 0.0f) == 0);
        }
    }
}

TEST_CASE("hud radio: only what is offered is drawn, each on its own side of the title") {
    traffic::PlayerCalls none = fullList();
    none.others = {};
    const std::size_t bare = DrawnList(none, "HILLSBORO", 640).v.size();
    for (int i = 0; i < 4; ++i) {
        CAPTURE(i);
        traffic::PlayerCalls one = none;
        one.others[static_cast<std::size_t>(i)] = fullList().others[static_cast<std::size_t>(i)];
        const DrawnList d(one, "WWWWWWWW WWWWWWW", 640);
        const DrawnList title(none, "WWWWWWWW WWWWWWW", 640);
        CHECK(d.v.size() > title.v.size());
        // What the choice adds, by its distance from the plate's middle.
        std::vector<Renderer2D::Vertex> added = d.v;
        for (const Renderer2D::Vertex& t : title.v) {
            const auto same = std::find_if(added.begin(), added.end(), [&](const auto& v) {
                return v.x == t.x && v.y == t.y && v.r == t.r && v.a == t.a;
            });
            if (same != added.end()) added.erase(same);
        }
        int wrongSide = 0;
        for (const Renderer2D::Vertex& v : added) {
            const bool ok = i == 0   ? v.y < 108
                            : i == 2 ? v.y > 146
                            : i == 1 ? v.x > 320 + 54
                                     : v.x < 320 - 54;
            if (!ok) ++wrongSide;
        }
        CHECK(wrongSide == 0);
    }
    CHECK(DrawnList(fullList(), "HILLSBORO", 640).v.size() > bare);
}

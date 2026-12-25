#include "hud/RadioList.h"

#include <cstdio>
#include <cstring>

namespace fsim {
namespace {

constexpr float kPlateAlpha = 0.85f, kEdgeAlpha = 0.6f;
constexpr float kMidXPx = 320.0f;  // of the 640-wide design, like the zone
// Baselines, and the sizes of the arrows.
constexpr float kUpBaselinePx = 91.0f, kDownBaselinePx = 170.0f;
constexpr float kMidYPx = 126.0f;     // the title, the left and the right choice
constexpr float kLineStepPx = 16.0f;  // of a choice or a title in two lines
constexpr float kArrowOutPx = 66.0f;  // left and right arrows, from the middle
constexpr float kArrowUpYPx = 103.0f, kArrowDownYPx = 151.0f;
constexpr float kArrowPx = 5.0f;      // half its base, and its height
constexpr float kLabelOutPx = 80.0f;  // left and right choices start here, from the middle
constexpr int kLineChars = 16;        // a station's name; 16 of size S fit between the arrows
constexpr int kTitleChars = 11;       // of size M between them; longer: size S
constexpr int kSideChars = 13;        // of size M beside an arrow; longer: size S

struct Lines {
    char first[24] = {0};
    char second[24] = {0};
};

// `text` in one line when it has `most` characters or fewer, else broken at the last space that
// leaves no more than that on the first line.
Lines wrap(const char* text, int most) {
    Lines out;
    const int len = static_cast<int>(std::strlen(text));
    int cut = len;
    if (len > most)
        for (int i = most; i > 0; --i)
            if (text[i] == ' ') {
                cut = i;
                break;
            }
    std::snprintf(out.first, sizeof out.first, "%.*s", cut, text);
    if (cut < len) std::snprintf(out.second, sizeof out.second, "%s", text + cut + 1);
    return out;
}

TextSize sizeFor(const char* text) {
    return StrokeFont::cellCount(text) > kSideChars ? TextSize::S : TextSize::M;
}

// One or two lines around `middleY`.
void stack(Renderer2D& r, float x, float middleY, const Lines& l, HAlign h, TextSize size,
           Color c) {
    const bool two = l.second[0] != 0;
    const float baseline = middleY + StrokeFont::capHeightPx(size) * 0.5f;
    const float y = two ? baseline - kLineStepPx * 0.5f : baseline;
    r.text(x, y, l.first, size, c, h);
    if (two) r.text(x, y + kLineStepPx, l.second, size, c, h);
}

}  // namespace

void drawRadioList(Renderer2D& r, const traffic::PlayerCalls& calls, const char* station,
                   Color accent) {
    const HudRect& z = hudzones::kRadioList;
    const float left = r.centered(z.x), mid = r.centered(kMidXPx);
    r.fillRect(left, z.y, z.w, z.h, colors::kBlack.withAlpha(kPlateAlpha));
    r.setLineWidth(1.0f);
    r.strokeRect(left + 1, z.y + 1, z.w - 2, z.h - 2, accent.withAlpha(kEdgeAlpha));

    const bool no = calls.no != traffic::RadioNo::None;
    Lines title;
    if (no) {
        title = wrap(traffic::radioNoText(calls.no), kSideChars);
    } else if (station && station[0] != 0) {
        std::snprintf(title.first, sizeof title.first, "%.*s", kLineChars, station);
        std::snprintf(title.second, sizeof title.second, "TOWER");
    } else {
        std::snprintf(title.first, sizeof title.first, "TOWER");
    }
    const bool shortTitle = StrokeFont::cellCount(title.first) <= kTitleChars &&
                            StrokeFont::cellCount(title.second) <= kTitleChars;
    stack(r, mid, kMidYPx, title, HAlign::Center, shortTitle ? TextSize::M : TextSize::S, accent);

    for (int i = 0; i < static_cast<int>(calls.others.size()); ++i) {
        const traffic::PlayerCall call = calls.others[static_cast<std::size_t>(i)];
        if (call == traffic::PlayerCall::None) continue;
        char label[48];
        if (call == traffic::PlayerCall::OtherTower)
            std::snprintf(label, sizeof label, "%s %s", traffic::playerCallName(call), calls.other);
        else
            std::snprintf(label, sizeof label, "%s", traffic::playerCallName(call));
        const Color white = colors::kWhite;
        constexpr float a = kArrowPx;
        switch (i) {
        case 0:  // up
            r.text(mid, kUpBaselinePx, label, TextSize::M, white, HAlign::Center);
            r.fillTriangle({mid, kArrowUpYPx - a}, {mid + a, kArrowUpYPx}, {mid - a, kArrowUpYPx},
                           accent);
            break;
        case 2:  // down
            r.text(mid, kDownBaselinePx, label, TextSize::M, white, HAlign::Center);
            r.fillTriangle({mid - a, kArrowDownYPx}, {mid + a, kArrowDownYPx},
                           {mid, kArrowDownYPx + a}, accent);
            break;
        default: {  // 1 right, 3 left
            const float side = i == 1 ? 1.0f : -1.0f;
            const float x = mid + side * kArrowOutPx;
            r.fillTriangle({x + side * a, kMidYPx}, {x, kMidYPx - a}, {x, kMidYPx + a}, accent);
            const Lines l = wrap(label, 10);
            const TextSize first = sizeFor(l.first), second = sizeFor(l.second);
            stack(r, mid + side * kLabelOutPx, kMidYPx, l, i == 1 ? HAlign::Left : HAlign::Right,
                  first == TextSize::S || second == TextSize::S ? TextSize::S : TextSize::M, white);
            break;
        }
        }
    }
}

}  // namespace fsim

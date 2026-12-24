#include "hud/RadioPanel.h"

#include <algorithm>
#include <cstring>

namespace fsim {

namespace {

constexpr float kTextAlpha = 0.85f, kReadBackAlpha = 0.6f;

// Characters [from, to) of a row, at the cells they have in the whole line.
void piece(Renderer2D& r, const char* row, int from, int to, float baselineY, Color c) {
    if (to <= from) return;
    char buf[traffic::kRadioRowChars + 1];
    std::memcpy(buf, row + from, static_cast<std::size_t>(to - from));
    buf[to - from] = '\0';
    const float x = r.leftX() + hudzones::kRadioPanel.x +
                    static_cast<float>(from) * StrokeFont::advancePx(TextSize::S);
    r.text(x, baselineY, buf, TextSize::S, c);
}

}  // namespace

void drawRadioPanel(Renderer2D& r, const traffic::RadioText& text, Color accent) {
    float baselineY = hudzones::kRadioRow1BaselinePx;
    for (const traffic::RadioText::Row& row : text.rows) {
        const int len = static_cast<int>(std::strlen(row.text));
        const int a = std::clamp(row.stationAt, 0, len);
        const int b = std::clamp(row.stationAt + row.stationLen, a, len);
        const float alpha = row.readBack ? kReadBackAlpha : kTextAlpha;
        const Color white = colors::kWhite.withAlpha(alpha);
        piece(r, row.text, 0, a, baselineY, white);
        piece(r, row.text, a, b, baselineY, accent.withAlpha(alpha));
        piece(r, row.text, b, len, baselineY, white);
        baselineY = hudzones::kRadioRow2BaselinePx;
    }
}

}  // namespace fsim

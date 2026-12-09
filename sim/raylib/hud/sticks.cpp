#include "hud/sticks.hpp"

#include "hud/style.hpp"

#include <raylib.h>

#include <algorithm>

namespace sim::hud {

namespace {

// Each box is this share of the window's height, about as big as the FPV simulators draw theirs,
// so it grows and shrinks with the window. The gap between the boxes, the dot and the lines are
// shares of the box.
constexpr float kBoxShareOfHeight = 0.1F;
constexpr float kGapShareOfBox = 0.25F;
constexpr float kDotShareOfBox = 0.07F;
constexpr float kLineShareOfBox = 0.012F;

constexpr Color kCross{220, 220, 220, 60};
constexpr Color kDot = WHITE;

// One stick's box, `size` pixels square with its top left at (x, y), and `caption` over it:
// `across` from -1 (left) to +1 (right), `up` from -1 (bottom) to +1 (top).
void draw_stick(float x, float y, float size, const char* caption, float across, float up) {
    const auto caption_width = static_cast<float>(MeasureText(caption, kSmallFontPx));
    note(caption, static_cast<int>(x + ((size - caption_width) / 2.0F)),
         static_cast<int>(y) - kLinePx + 2);
    draw_box(Rectangle{x, y, size, size});
    const float line = std::max(1.0F, size * kLineShareOfBox);
    const float mid_x = x + (size / 2.0F);
    const float mid_y = y + (size / 2.0F);
    DrawLineEx(Vector2{mid_x, y}, Vector2{mid_x, y + size}, line, kCross);
    DrawLineEx(Vector2{x, mid_y}, Vector2{x + size, mid_y}, line, kCross);
    // The dot's middle stops a radius short of the edge, so all of it stays in the box.
    const float radius = size * kDotShareOfBox;
    const float reach = (size / 2.0F) - radius;
    const Vector2 dot{mid_x + (std::clamp(across, -1.0F, 1.0F) * reach),
                      mid_y - (std::clamp(up, -1.0F, 1.0F) * reach)};
    DrawCircleV(dot, radius, kDot);
}

} // namespace

void draw_sticks(const StickPositions& sticks) {
    const auto screen_w = static_cast<float>(GetScreenWidth());
    const auto screen_h = static_cast<float>(GetScreenHeight());
    const float size = screen_h * kBoxShareOfHeight;
    const float gap = size * kGapShareOfBox;
    const float x = (screen_w - ((2.0F * size) + gap)) / 2.0F;
    const float y = screen_h - static_cast<float>(kMarginPx + kLinePx) - size; // above the keys
    draw_stick(x, y, size, "throttle / yaw", sticks.yaw, sticks.throttle);
    draw_stick(x + size + gap, y, size, "pitch / roll", sticks.roll, sticks.pitch);
}

} // namespace sim::hud

#include "hud/hud.hpp"

#include "hud/numbers.hpp"
#include "hud/sticks.hpp"
#include "hud/style.hpp"

#include <raylib.h>

namespace sim::hud {

namespace {

void draw_keys() {
    text("R reset   P pause   Esc quit", kMarginPx, GetScreenHeight() - kMarginPx - kFontPx,
         kLabel);
}

} // namespace

void draw(const Input& in) {
    draw_numbers(in);
    draw_sticks(in.sticks);
    draw_keys();
}

} // namespace sim::hud

#include "hud/style.hpp"

namespace sim::hud {

namespace {

constexpr Color kBoxFill{0, 0, 0, 110};
constexpr Color kBoxEdge{220, 220, 220, 170};

// How far down its line a small note sits, so it lines up with the big text beside it.
constexpr int kNoteDropPx = 5;

} // namespace

void text(const char* s, int x, int y, Color colour, int size) {
    DrawText(s, x + 1, y + 1, size, BLACK);
    DrawText(s, x, y, size, colour);
}

void note(const char* s, int x, int y) {
    text(s, x, y + kNoteDropPx, kLabel, kSmallFontPx);
}

void draw_box(Rectangle r) {
    DrawRectangleRec(r, kBoxFill);
    DrawRectangleLinesEx(r, 1.0F, kBoxEdge);
}

double num(float value) {
    return value == 0.0F ? 0.0 : static_cast<double>(value);
}

} // namespace sim::hud

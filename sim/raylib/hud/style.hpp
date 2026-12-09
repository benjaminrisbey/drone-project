#pragma once

// How the HUD looks, shared by all its parts: raylib's own font with a dark shadow, so text reads
// over the ground and the sky alike; small grey notes saying what things are; its sizes and
// colours; and its boxes, a faint dark fill with a light outline, as the FPV simulators draw their
// stick boxes. Only drone_sim links this.

#include <raylib.h>

namespace sim::hud {

inline constexpr int kFontPx = 18;
inline constexpr int kSmallFontPx = 10;
inline constexpr int kLinePx = 22;
inline constexpr int kMarginPx = 12; // from the window's edges
inline constexpr int kPadPx = 8;     // inside a box, round what's in it
inline constexpr int kBoxGapPx = 8;  // between boxes

inline constexpr Color kText{235, 235, 235, 255};
inline constexpr Color kLabel{150, 150, 150, 255};
inline constexpr Color kAlert{255, 110, 100, 255};

// Writes `s` with its top left at (x, y).
void text(const char* s, int x, int y, Color colour, int size = kFontPx);

// Writes a small grey note on what something is, on the line of text whose top is at y.
void note(const char* s, int x, int y);

// A box: a faint dark fill, so what's behind doesn't run through what's in it, and a light outline.
void draw_box(Rectangle r);

// A float as raylib's printf-style TextFormat takes it, a double. An exact zero comes back as 0,
// never -0 (as minus the height does on the ground).
[[nodiscard]] double num(float value);

} // namespace sim::hud

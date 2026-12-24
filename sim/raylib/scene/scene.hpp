#pragma once

// The 3D scene, drawn with raylib from the quad's own camera: the sky, the tiled ground and the
// hoops. The quad itself isn't drawn, since you're looking out of it. Only drone_sim links this;
// the physics never sees raylib.

#include <sim/quad.hpp>
#include <sim/world.hpp>

#include <raylib.h>

#include <vector>

namespace sim {

// The quad's own camera, for a quad in state `s`: tilted up 25 degrees, as a racing quad's is, 6 cm
// ahead of its middle, with a wide lens.
[[nodiscard]] Camera3D fpv_camera(const QuadState& s);

// The ground: one grey, marked out in tiles a metre square by lighter lines, out to where the
// camera stops drawing, wherever the camera is. It lives on the graphics card, so make it once the
// window is open and let it go before the window closes.
class GroundTiles {
public:
    GroundTiles();
    ~GroundTiles();
    GroundTiles(const GroundTiles&) = delete;
    GroundTiles& operator=(const GroundTiles&) = delete;
    GroundTiles(GroundTiles&&) = delete;
    GroundTiles& operator=(GroundTiles&&) = delete;

    // Draws it for a camera at `eye`, raylib's axes: it reaches as far as that camera draws.
    void draw(Vector3 eye) const;

private:
    Texture2D tiles_{};
    Model model_{};
};

// Clears the window to the sky, then draws the ground and the hoops (the same triangles the physics
// hits) as seen from `camera`.
void draw_scene(const Camera3D& camera, const GroundTiles& ground,
                const std::vector<Triangle>& hoops);

} // namespace sim
